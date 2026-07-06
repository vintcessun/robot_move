// 音频任务模块
// 移植自 C++ AudioTask（audio.cpp/audio.hpp）。
// 通过 UART 控制语音播报模块，协议帧: 0xAA 0x55 0xFF code 0xFB。
// 同时监听语音模块返回的唤醒/识别结果，触发舵机或表情动作。
//
// 引脚分配（按实际接线修改）:
//   AUDIO_TX_PIN = GPIO16 (UART2 TX)
//   AUDIO_RX_PIN = GPIO15 (UART2 RX)
// 波特率: 9600（依语音模块型号可能需要调整）

use defmt::{error, info, warn};
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, with_timeout};
use embedded_io_async::Write;
use esp_hal::{Async, uart::Uart};

use crate::channels::{AUDIO_CH, SERVO_CH, ServoCmd};

/// 音频任务（Embassy task），对应 C++ AudioTask::begin() + run()。
///
/// 拥有 UART2 的 TX 与 RX，循环监听语音模块输出（select 模式），
/// 同时通过 AUDIO_CH 接收外部下发的语音播报命令。
#[embassy_executor::task]
pub async fn audio_task(uart: Uart<'static, Async>) {
    info!("[audio] task started");

    // esp-hal Uart::split() 返回 (UartRx, UartTx)
    let (mut rx, mut tx) = uart.split();

    loop {
        // select: 同时等待 UART 上行数据 或 外部播报命令
        // UFCS 调用 embedded_io_async::Read::read 以避免与同名的阻塞式 inherent read 冲突
        let read_fut = async {
            let mut b = [0u8; 1];
            rx.read_async(&mut b).await.map(|_| b[0])
        };

        match select(read_fut, AUDIO_CH.receive()).await {
            Either::First(Ok(0x55)) => {
                // 收到 0x55 前导字节，等待命令字节（最多 100ms）
                let cmd_result = with_timeout(Duration::from_millis(100), async {
                    let mut c = [0u8; 1];
                    rx.read_async(&mut c).await.map(|_| c[0])
                })
                .await;

                match cmd_result {
                    Ok(Ok(cmd)) => handle_voice_cmd(cmd).await,
                    Ok(Err(_)) => error!("[audio] UART RX error reading cmd byte"),
                    Err(_) => warn!("[audio] timeout waiting for voice cmd byte"),
                }
            }
            Either::First(Ok(_)) => {} // 其他字节，忽略
            Either::First(Err(_)) => error!("[audio] UART RX error"),
            Either::Second(code) => {
                // 收到外部播报命令
                send_speak_cmd(&mut tx, code).await;
            }
        }
    }
}

/// 处理语音模块识别结果，对应 C++ AudioTask::run() 中的 switch(cmd)
async fn handle_voice_cmd(cmd: u8) {
    match cmd {
        0x01 => {
            info!("[audio] voice cmd: Hello tata");
        }
        0x02 => {
            info!("[audio] voice cmd: servo action 11");
            SERVO_CH.send(ServoCmd::RunAction(11)).await;
        }
        0x03 => {
            info!("[audio] voice cmd: servo action 4");
            SERVO_CH.send(ServoCmd::RunAction(4)).await;
        }
        0x04 => {
            info!("[audio] voice cmd: face 19 (stub - LCD not connected)");
        }
        0x05 => {
            info!("[audio] voice cmd: face animation (stub - LCD not connected)");
        }
        0x06 => {
            info!("[audio] voice cmd: servo action 8");
            SERVO_CH.send(ServoCmd::RunAction(8)).await;
        }
        0x07 => {
            info!("[audio] voice cmd: servo action 7");
            SERVO_CH.send(ServoCmd::RunAction(7)).await;
        }
        _ => {
            warn!("[audio] unknown voice cmd: 0x{:02X}", cmd);
        }
    }
}

/// 发送语音播报命令帧，对应 C++ AudioTask::send_cmd(code)
/// 帧格式: 0xAA 0x55 0xFF code 0xFB
pub async fn send_speak_cmd(tx: &mut esp_hal::uart::UartTx<'static, Async>, code: u8) {
    let frame = [0xAA_u8, 0x55, 0xFF, code, 0xFB];
    info!("[audio] send speak cmd: 0x{:02X}", code);
    if tx.write_all(&frame).await.is_err() {
        error!("[audio] UART write error");
    }
    // 使用继承异步方法 flush_async 避免与同名同步方法歧义
    if tx.flush_async().await.is_err() {
        error!("[audio] UART flush error");
    }
}
