// 控制器任务模块
// 移植自 C++ ControllerTask（controller.cpp/controller.hpp）。
// 通过 TCP 连接服务器，接收二进制命令并分发执行。
//
// 命令协议 (与服务端对接):
//   0x01: 表情切换  [cmd(1) + index(1)]        → stub (无 LCD)
//   0x02: 动作切换  [cmd(1) + index(1)]        → servo RunAction
//   0x03: 音频播放  [cmd(1) + len_hi(1) + len_lo(1) + data(N)] → stub
//   0x04: 摄像头    [cmd(1) + 4bytes]           → stub
//   0x05: LCD 帧    [cmd(1) + 8*124 bytes]      → stub
//   0x06: 自定义舵机 [cmd(1) + count(1) + (id2+pos2+dur2)*N] → servo Dynamic
//   0x07: 语音播报  [cmd(1) + code(1)]          → audio send_cmd
//
// 应答: 每条命令处理完后发送 0x00 表示 OK。

use defmt::{error, info, warn};
use embassy_net::{IpAddress, IpEndpoint, Stack, tcp::TcpSocket};
use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};

use crate::channels::{AUDIO_CH, CAMERA_IP_CH, SERVO_CH, ServoCmd};

// 服务器地址（对应 C++ new ControllerTask("10.26.69.89", 9000)）
const SERVER_IP: IpAddress = IpAddress::v4(10, 26, 69, 89);
const SERVER_PORT: u16 = 9000;

// TCP 缓冲区大小
const RX_BUF_SIZE: usize = 4096;
const TX_BUF_SIZE: usize = 512;

// 最大命令缓冲（对应 C++ cmd_buf[1 + 8*124 + 2]）
const CMD_BUF_SIZE: usize = 1 + 8 * 124 + 2;

/// 控制器任务（Embassy task），对应 C++ ControllerTask::begin() + run()。
///
/// 建立 TCP 连接后循环读取命令帧并分发执行。
/// 连接失败或断开后自动重连（等待 2 秒）。
#[embassy_executor::task]
pub async fn controller_task(stack: &'static Stack<'static>) {
    info!(
        "[controller] task started, target {}:{}",
        SERVER_IP, SERVER_PORT
    );

    let mut rx_buf = [0u8; RX_BUF_SIZE];
    let mut tx_buf = [0u8; TX_BUF_SIZE];
    // 标记是否首次连接（首次连接时需要等待并转发摄像头 IP）
    let mut first_connection = true;

    loop {
        let mut socket = TcpSocket::new(*stack, &mut rx_buf, &mut tx_buf);
        socket.set_timeout(Some(Duration::from_secs(30)));

        let endpoint = IpEndpoint::new(SERVER_IP, SERVER_PORT);
        info!("[controller] connecting...");

        match socket.connect(endpoint).await {
            Ok(()) => {
                info!("[controller] connected to server");

                // 发送初始握手（对应 C++ char test_buf[] = {"Hello"}）
                if AsyncWrite::write_all(&mut socket, b"Hello").await.is_err() {
                    error!("[controller] failed to send hello");
                }

                // 首次连接：等待摄像头任务写入摄像头 IP，然后转发给服务器
                // 对应 C++ init_camera(controller) → controller->send({0x04, ip[0..4]})
                if first_connection {
                    first_connection = false;
                    match with_timeout(Duration::from_secs(30), CAMERA_IP_CH.receive()).await {
                        Ok(ip) => {
                            let msg = [0x04_u8, ip[0], ip[1], ip[2], ip[3]];
                            if AsyncWrite::write_all(&mut socket, &msg).await.is_err() {
                                error!("[controller] failed to send camera IP");
                            } else {
                                info!(
                                    "[controller] camera IP sent: {}.{}.{}.{}",
                                    ip[0], ip[1], ip[2], ip[3]
                                );
                            }
                        }
                        Err(_) => {
                            warn!("[controller] camera IP not available (timeout 30s), skipping");
                        }
                    }
                }

                run_session(&mut socket).await;
                info!("[controller] session ended, reconnecting in 2s");
            }
            Err(e) => {
                error!("[controller] connect failed: {:?}", e);
            }
        }
        drop(socket);
        Timer::after(Duration::from_secs(2)).await;
    }
}

/// 主命令循环，对应 C++ ControllerTask::run()
async fn run_session(socket: &mut TcpSocket<'_>) {
    let mut cmd_buf = [0u8; CMD_BUF_SIZE];
    let ok_msg = [0x00_u8];

    loop {
        // Step 1: 读取命令字节
        if read_exact(socket, &mut cmd_buf[..1]).await.is_err() {
            break;
        }
        let cmd = cmd_buf[0];

        // Step 2: 确定基础长度（base_len）
        let base_len = cmd_base_len(cmd);
        if base_len == 0 {
            warn!("[controller] unknown cmd 0x{:02X}, discarding", cmd);
            continue;
        }

        // Step 3: 读取剩余基础字节
        if base_len > 1 && read_exact(socket, &mut cmd_buf[1..base_len]).await.is_err() {
            break;
        }

        // Step 4: 确定完整帧长度（total）
        let total = cmd_expected_len(&cmd_buf[..base_len]);
        if total == 0 || total > CMD_BUF_SIZE {
            error!(
                "[controller] invalid frame len for 0x{:02X}: total={}",
                cmd, total
            );
            continue;
        }

        // Step 5: 读取剩余载荷
        if total > base_len
            && read_exact(socket, &mut cmd_buf[base_len..total])
                .await
                .is_err()
        {
            break;
        }

        info!("[controller] cmd 0x{:02X} ({} bytes) received", cmd, total);

        // Step 6: 发送 OK 应答
        if AsyncWrite::write_all(socket, &ok_msg).await.is_err() {
            break;
        }

        // Step 7: 分发命令
        dispatch_cmd(&cmd_buf[..total]).await;
    }
}

/// 分发命令到对应功能模块，对应 C++ ControllerTask::run() 中的 switch(cmd)
async fn dispatch_cmd(buf: &[u8]) {
    let cmd = buf[0];
    match cmd {
        0x01 => {
            // 表情切换（原 C++ faces[idx].display()，无 LCD 时 stub）
            let idx = buf[1];
            info!("[controller] face switch idx={} (stub - no LCD)", idx);
        }
        0x02 => {
            // 动作切换 → servo_tasks[idx]()
            let idx = buf[1];
            if idx < 16 {
                info!("[controller] action switch idx={}", idx);
                SERVO_CH.send(ServoCmd::RunAction(idx)).await;
            } else {
                error!("[controller] invalid action index {}", idx);
            }
        }
        0x03 => {
            // 音频播放（原 C++ AudioTask stub，暂未实现具体音频流）
            let len = ((buf[1] as u32) << 8) | (buf[2] as u32);
            info!("[controller] audio play {} bytes (stub)", len);
        }
        0x04 => {
            // 摄像头播放（原 C++ Camera stub）
            info!("[controller] camera play (stub - no camera)");
        }
        0x05 => {
            // LCD 帧播放（原 C++ Frame::display_dynamic(...)，无 LCD 时 stub）
            info!("[controller] lcd frame play (stub - no LCD)");
        }
        0x06 => {
            // 自定义舵机动作序列
            let payload_len = buf[1] as usize;
            if !payload_len.is_multiple_of(6) {
                error!(
                    "[controller] invalid custom action payload len {}",
                    payload_len
                );
                return;
            }
            let steps = payload_len / 6;
            info!("[controller] custom action {} steps", steps);
            for i in 0..steps {
                let base = 2 + i * 6;
                let servo_id = ((buf[base] as u16) << 8) | (buf[base + 1] as u16);
                let position = ((buf[base + 2] as u16) << 8) | (buf[base + 3] as u16);
                let duration = ((buf[base + 4] as u16) << 8) | (buf[base + 5] as u16);

                if servo_id > 0xFF {
                    error!("[controller] servo id {} out of range", servo_id);
                    continue;
                }
                SERVO_CH
                    .send(ServoCmd::Dynamic {
                        id: servo_id as u8,
                        pos: position,
                        duration,
                    })
                    .await;
            }
        }
        0x07 => {
            // 语音播报 → audio_task->send_cmd(code)
            let code = buf[1];
            if (1..=6).contains(&code) {
                info!("[controller] speak code {}", code);
                AUDIO_CH.send(code).await;
            } else {
                error!("[controller] invalid speak code {}", code);
            }
        }
        _ => {
            warn!("[controller] unhandled cmd 0x{:02X}", cmd);
        }
    }
}

/// 命令基础字节数（读到多少字节才能知道完整帧长度）
/// 对应 C++ ControllerTask::cmd_base_len()
fn cmd_base_len(cmd: u8) -> usize {
    match cmd {
        0x01 => 1,
        0x02 => 1,
        0x03 => 3, // 需要 2 字节长度才能算 total
        0x04 => 1,
        0x05 => 1,
        0x06 => 2, // 需要 1 字节 payload_len
        0x07 => 1,
        _ => 0,
    }
}

/// 计算完整帧长度，对应 C++ ControllerTask::cmd_expected_len()
fn cmd_expected_len(buf: &[u8]) -> usize {
    match buf[0] {
        0x01 => 2,
        0x02 => 2,
        0x03 => 3 + (((buf[1] as usize) << 8) | (buf[2] as usize)),
        0x04 => 5,
        0x05 => 1 + 8 * 124,
        0x06 => 2 + buf[1] as usize,
        0x07 => 2,
        _ => 0,
    }
}

/// 辅助：精确读取 N 字节，对应 FreeRTOS StreamBuffer 的逐字节累积
async fn read_exact(
    socket: &mut TcpSocket<'_>,
    buf: &mut [u8],
) -> Result<(), embassy_net::tcp::Error> {
    let mut pos = 0;
    while pos < buf.len() {
        // 使用 UFCS 调用 embedded_io_async::Read::read 以避免方法名冲突
        match AsyncRead::read(socket, &mut buf[pos..]).await {
            Ok(0) => return Err(embassy_net::tcp::Error::ConnectionReset),
            Ok(n) => pos += n,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
