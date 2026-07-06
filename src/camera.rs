/// 摄像头模块
///
/// 移植自 C++ CameraModule（camera.hpp / camera.cpp）。
/// 通过 UART 向摄像头模组发送文本 AT 命令，配置 WiFi，查询 IP 地址，
/// 并将摄像头 IP 写入 CAMERA_IP_CH 供控制器任务转发给 TCP 服务器。
///
/// 引脚分配（对应 C++ UART4）:
///   CAMERA_TX_PIN = GPIO43  (UART0 TX → 摄像头 RX)
///   CAMERA_RX_PIN = GPIO44  (UART0 RX ← 摄像头 TX)
/// 波特率: 115200
///
/// AT 命令序列（对应 C++ camera->connect_wifi() + camera->get_ip()）:
///   1. "sta_ssid:HONOR"      → 等待 "OK"（5000ms）
///   2. "sta_pd:8888888888"   → 等待 "OK"（5000ms）
///   3. "wifi_mode:1"         → 等待 "OK"（5000ms）
///   4. "sta_ip"              → 等待 "sta_ip:X.X.X.X\r\n"（10000ms）
use defmt::{debug, error, info};
use embassy_time::{Duration, with_timeout};
use embedded_io_async::Write;
use esp_hal::{
    Async,
    uart::{Uart, UartRx, UartTx},
};

use crate::channels::CAMERA_IP_CH;

// WiFi 配置（与 C++ new_thread0_entry.cpp 中保持一致）
const WIFI_SSID: &str = "HONOR";
const WIFI_PASSWORD: &str = "8888888888";

/// 摄像头初始化任务（Embassy task）
///
/// 对应 C++ init_ip() + camera->connect_wifi() + camera->get_ip() + init_camera()。
/// 成功获取摄像头 IP 后写入 CAMERA_IP_CH，由 controller_task 转发给 TCP 服务器。
#[embassy_executor::task]
pub async fn camera_task(uart: Uart<'static, Async>) {
    info!("[camera] task started");

    let (mut rx, mut tx) = uart.split();

    // Step 1: 配置摄像头 WiFi SSID（对应 C++ cam_send_cmd("sta_ssid:HONOR", ...)）
    debug!("[camera] sending sta_ssid");
    if !send_cmd_wait_ok(
        &mut tx,
        &mut rx,
        &[b"sta_ssid:", WIFI_SSID.as_bytes()],
        5000,
    )
    .await
    {
        error!("[camera] sta_ssid command failed");
        return;
    }

    // Step 2: 配置摄像头 WiFi 密码
    debug!("[camera] sending sta_pd");
    if !send_cmd_wait_ok(
        &mut tx,
        &mut rx,
        &[b"sta_pd:", WIFI_PASSWORD.as_bytes()],
        5000,
    )
    .await
    {
        error!("[camera] sta_pd command failed");
        return;
    }

    // Step 3: 设置 WiFi 工作模式为 STA
    debug!("[camera] sending wifi_mode:1");
    if !send_cmd_wait_ok(&mut tx, &mut rx, &[b"wifi_mode:1"], 5000).await {
        error!("[camera] wifi_mode command failed");
        return;
    }

    info!("[camera] WiFi configured");

    // Step 4: 查询摄像头 IP（对应 C++ camera->get_ip()）
    debug!("[camera] querying sta_ip");
    match query_ip(&mut tx, &mut rx).await {
        Some(ip) => {
            info!("[camera] IP: {}.{}.{}.{}", ip[0], ip[1], ip[2], ip[3]);
            // 写入通道，controller_task 读取后发给 TCP 服务器
            // 对应 C++ init_camera(controller) → controller->send({0x04, ip...})
            CAMERA_IP_CH.send(ip).await;
        }
        None => {
            error!("[camera] failed to get camera IP");
        }
    }

    // 初始化完成后空转（保持 UART 外设占用）
    loop {
        embassy_time::Timer::after(Duration::from_secs(60)).await;
    }
}

/// 发送 AT 命令（多段拼接）并等待 "OK" 响应
///
/// 对应 C++ cam_send_cmd() = cam_uart_write() + cam_wait_ok()
async fn send_cmd_wait_ok(
    tx: &mut UartTx<'static, Async>,
    rx: &mut UartRx<'static, Async>,
    parts: &[&[u8]],
    timeout_ms: u64,
) -> bool {
    for part in parts {
        if tx.write_all(part).await.is_err() {
            error!("[camera] UART write error");
            return false;
        }
    }
    if tx.flush_async().await.is_err() {
        error!("[camera] UART flush error");
        return false;
    }
    wait_ok(rx, timeout_ms).await
}

/// 等待 UART 接收到 "OK" 字符串（状态机匹配）
///
/// 对应 C++ cam_wait_ok()：逐字节读取，遇 'O' 再匹配 'K'
async fn wait_ok(rx: &mut UartRx<'static, Async>, timeout_ms: u64) -> bool {
    let result = with_timeout(Duration::from_millis(timeout_ms), async {
        let mut match_pos: usize = 0;
        loop {
            let mut b = [0u8; 1];
            if rx.read_async(&mut b).await.is_err() {
                return false;
            }
            let ch = b[0];
            // 对应 C++ cam_wait_ok() 中的 match/mismatch 逻辑
            if ch == b"OK"[match_pos] {
                match_pos += 1;
                if match_pos == 2 {
                    return true;
                }
            } else {
                match_pos = if ch == b'O' { 1 } else { 0 };
            }
        }
    })
    .await;
    result.unwrap_or(false)
}

/// 发送 "sta_ip" 命令并解析摄像头 IP 地址
///
/// 对应 C++ CameraModule::get_ip()：
///   发送 "sta_ip" → 读取一行响应 → 解析 "sta_ip:X.X.X.X" 格式
async fn query_ip(
    tx: &mut UartTx<'static, Async>,
    rx: &mut UartRx<'static, Async>,
) -> Option<[u8; 4]> {
    if tx.write_all(b"sta_ip").await.is_err() {
        return None;
    }
    if tx.flush_async().await.is_err() {
        return None;
    }

    let result = with_timeout(Duration::from_millis(10_000), async {
        let mut line_buf = [0u8; 64];
        let mut pos = 0usize;

        // 读取一行（遇 \r 或 \n 且有内容时停止）
        loop {
            let mut b = [0u8; 1];
            if rx.read_async(&mut b).await.is_err() {
                return None;
            }
            let ch = b[0];
            if ch == b'\n' || ch == b'\r' {
                if pos > 0 {
                    break;
                }
            } else if pos < line_buf.len() - 1 {
                line_buf[pos] = ch;
                pos += 1;
            }
        }
        parse_ip(&line_buf[..pos])
    })
    .await;

    result.unwrap_or(None)
}

/// 解析 "sta_ip:X.X.X.X" 格式字节串，返回 IPv4 地址
///
/// 对应 C++ CameraModule::get_ip() 中的 std::from_chars 解析逻辑
fn parse_ip(data: &[u8]) -> Option<[u8; 4]> {
    const PREFIX: &[u8] = b"sta_ip:";
    if data.len() <= PREFIX.len() || !data.starts_with(PREFIX) {
        return None;
    }
    let ip_part = &data[PREFIX.len()..];

    let mut ip = [0u8; 4];
    let mut octet_idx = 0usize;
    let mut val: u16 = 0;
    let mut has_digit = false;

    let mut i = 0usize;
    loop {
        let is_end = i == ip_part.len();
        let is_dot = !is_end && ip_part[i] == b'.';

        if is_end || is_dot {
            if !has_digit || octet_idx >= 4 || val > 255 {
                return None;
            }
            ip[octet_idx] = val as u8;
            octet_idx += 1;
            val = 0;
            has_digit = false;
            if is_end {
                break;
            }
        } else {
            let ch = ip_part[i];
            if !ch.is_ascii_digit() {
                return None;
            }
            val = val * 10 + (ch - b'0') as u16;
            has_digit = true;
        }
        i += 1;
    }

    if octet_idx == 4 { Some(ip) } else { None }
}
