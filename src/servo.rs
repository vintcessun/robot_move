/// 舵机总线驱动模块
///
/// 移植自 C++ servo.hpp / servo.cpp / task.cpp。
/// 协议: HiWonder 总线舵机，半双工串口（RS-485），帧格式:
///   0x55 0x55 ID 7 0x01 pos_lo pos_hi dur_lo dur_hi checksum
/// 校验: ~(ID + 7 + 0x01 + pos_lo + pos_hi + dur_lo + dur_hi)
///
/// 引脚分配（对应 C++ BSP_IO_PORT_01_PIN_13/12）:
///   SERVO_TX_PIN  = GPIO17  (UART1 TX)
///   SERVO_DE_PIN  = GPIO18  (RS-485 DE，高电平=发送使能，对应 C++ PIN_01_13)
///   SERVO_NRE_PIN = GPIO19  (RS-485 nRE，低电平=禁止接收，对应 C++ PIN_01_12)
use defmt::{debug, error, info, warn};
use embassy_time::{Duration, Timer};
use embedded_io_async::Write;
use esp_hal::{Async, gpio::Output, uart::UartTx};

use crate::channels::{SERVO_CH, ServoCmd};

// ─── 舵机帧构建 ──────────────────────────────────────────────────────────────

/// 构建 HiWonder 舵机协议帧（10 字节）
pub fn build_servo_frame(id: u8, pos: u16, duration: u16) -> [u8; 10] {
    let mut frame = [0u8; 10];
    frame[0] = 0x55;
    frame[1] = 0x55;
    frame[2] = id;
    frame[3] = 7;
    frame[4] = 0x01; // MOVE_TIME_WRITE
    frame[5] = (pos & 0xFF) as u8;
    frame[6] = (pos >> 8) as u8;
    frame[7] = (duration & 0xFF) as u8;
    frame[8] = (duration >> 8) as u8;
    let mut sum: u8 = 0;
    for &b in frame[2..9].iter() {
        sum = sum.wrapping_add(b);
    }
    frame[9] = !sum;
    frame
}

// ─── 预设动作序列表 ──────────────────────────────────────────────────────────

/// 单个动作步骤: (servo_id, position, duration_ms, delay_after_ms)
pub type ServoStep = (u8, u16, u16, u16);

/// 动作序列表，共 16 个预设动作（对应 C++ servo_tasks[0..15]）
pub const SERVO_ACTIONS: [&[ServoStep]; 16] = [
    // task_0: 全部归零位
    &[
        (1, 500, 500, 0),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (4, 500, 500, 0),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_1
    &[
        (3, 400, 500, 0),
        (2, 400, 500, 500),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (6, 500, 500, 0),
        (5, 500, 500, 0),
    ],
    // task_2
    &[
        (6, 600, 500, 0),
        (5, 600, 500, 500),
        (3, 600, 500, 0),
        (2, 600, 500, 500),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (6, 500, 500, 0),
        (5, 500, 500, 0),
    ],
    // task_3
    &[
        (6, 600, 500, 0),
        (5, 600, 500, 500),
        (6, 700, 500, 500),
        (2, 600, 500, 0),
        (3, 600, 500, 0),
        (6, 600, 500, 500),
        (5, 500, 500, 0),
        (3, 500, 500, 0),
        (2, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_4
    &[
        (1, 600, 1000, 0),
        (4, 600, 1000, 0),
        (2, 700, 1000, 0),
        (3, 700, 1000, 500),
        (4, 500, 1000, 0),
        (5, 700, 1000, 0),
        (1, 600, 1000, 0),
        (6, 700, 1000, 500),
        (1, 500, 1000, 0),
        (4, 400, 1000, 500),
        (2, 500, 1000, 0),
        (3, 500, 1000, 500),
        (4, 500, 1000, 0),
        (5, 500, 1000, 0),
        (6, 500, 1000, 0),
    ],
    // task_5
    &[
        (4, 400, 1000, 0),
        (1, 400, 1000, 0),
        (5, 700, 1000, 0),
        (6, 700, 1000, 500),
        (1, 500, 1000, 0),
        (2, 700, 1000, 0),
        (4, 600, 1000, 0),
        (3, 700, 1000, 500),
        (4, 500, 1000, 0),
        (1, 600, 1000, 500),
        (5, 500, 1000, 0),
        (6, 500, 1000, 500),
        (1, 500, 1000, 0),
        (2, 500, 1000, 0),
        (3, 500, 1000, 0),
    ],
    // task_6
    &[
        (2, 600, 500, 0),
        (3, 600, 500, 0),
        (5, 600, 500, 0),
        (6, 600, 500, 1000),
        (1, 500, 500, 0),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (4, 500, 500, 0),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_7
    &[
        (2, 700, 500, 0),
        (3, 700, 500, 0),
        (5, 300, 500, 0),
        (6, 300, 500, 1000),
        (1, 500, 500, 0),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (4, 500, 500, 0),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_8
    &[
        (1, 600, 1000, 0),
        (4, 600, 1000, 1000),
        (1, 600, 500, 0),
        (5, 600, 500, 0),
        (6, 600, 500, 1000),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
        (4, 500, 500, 0),
        (1, 500, 500, 0),
    ],
    // task_9
    &[
        (6, 600, 500, 0),
        (5, 600, 500, 500),
        (6, 700, 500, 500),
        (2, 600, 500, 0),
        (3, 600, 500, 0),
        (6, 600, 500, 500),
        (5, 500, 500, 0),
        (3, 500, 500, 0),
        (2, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_10
    &[
        (1, 600, 1000, 0),
        (4, 600, 1000, 0),
        (2, 300, 1000, 0),
        (3, 300, 1000, 500),
        (4, 500, 1000, 0),
        (5, 300, 1000, 0),
        (1, 500, 1000, 0),
        (6, 300, 1000, 500),
        (4, 400, 1000, 500),
        (2, 500, 1000, 0),
        (3, 500, 1000, 500),
        (4, 500, 1000, 0),
        (5, 500, 1000, 0),
        (6, 500, 1000, 0),
    ],
    // task_11（超长复合动作）
    &[
        (4, 400, 1000, 0),
        (1, 400, 1000, 0),
        (5, 700, 1000, 0),
        (6, 700, 1000, 500),
        (1, 500, 1000, 0),
        (2, 700, 1000, 0),
        (4, 600, 1000, 0),
        (3, 700, 1000, 500),
        (4, 500, 1000, 0),
        (1, 600, 1000, 500),
        (5, 500, 1000, 0),
        (6, 500, 1000, 500),
        (1, 500, 1000, 0),
        (2, 500, 1000, 0),
        (3, 500, 1000, 0),
        (1, 600, 1000, 0),
        (4, 600, 1000, 0),
        (2, 300, 1000, 0),
        (3, 300, 1000, 500),
        (4, 500, 1000, 0),
        (5, 300, 1000, 0),
        (1, 500, 1000, 0),
        (6, 300, 1000, 500),
        (4, 400, 1000, 500),
        (2, 500, 1000, 0),
        (3, 500, 1000, 500),
        (4, 500, 1000, 0),
        (5, 500, 1000, 0),
        (6, 500, 1000, 0),
    ],
    // task_12
    &[
        (1, 600, 1000, 0),
        (4, 600, 2000, 1000),
        (1, 600, 500, 0),
        (5, 550, 50, 0),
        (6, 600, 500, 1000),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
        (4, 500, 1000, 0),
        (1, 1000, 500, 500),
        (1, 500, 500, 0),
        (4, 500, 500, 0),
        (6, 500, 500, 0),
        (5, 500, 500, 0),
    ],
    // task_13
    &[
        (4, 400, 1000, 0),
        (1, 400, 1000, 1000),
        (4, 400, 500, 0),
        (2, 450, 500, 0),
        (3, 400, 500, 1000),
        (5, 500, 500, 0),
        (3, 500, 500, 0),
        (1, 500, 1000, 0),
        (4, 500, 1000, 0),
    ],
    // task_14
    &[
        (4, 400, 1000, 0),
        (1, 400, 1000, 1000),
        (5, 600, 500, 500),
        (6, 800, 500, 500),
        (5, 400, 500, 0),
        (6, 300, 500, 500),
        (4, 500, 500, 0),
        (1, 500, 500, 0),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
    ],
    // task_15
    &[
        (2, 600, 500, 0),
        (3, 600, 500, 0),
        (5, 600, 500, 0),
        (6, 600, 500, 1000),
        (1, 500, 500, 0),
        (2, 500, 500, 0),
        (3, 500, 500, 0),
        (4, 500, 500, 0),
        (5, 500, 500, 0),
        (6, 500, 500, 0),
    ],
];

// ─── 舵机 Embassy 任务 ────────────────────────────────────────────────────────

/// 舵机驱动任务。
///
/// 拥有 UART1 (TX) 与 RS-485 方向控制引脚，从 SERVO_CH 接收命令并执行。
/// 对应 C++ 的 init_servo() + servo_send_frame() + servo_send_dynamic()。
#[embassy_executor::task]
pub async fn servo_task(
    uart: UartTx<'static, Async>,
    de_pin: Output<'static>,
    nre_pin: Output<'static>,
) {
    info!("[servo] task started");

    let mut uart = uart;
    let mut de = de_pin;
    let mut nre = nre_pin;

    // 初始化为接收模式: DE=LOW, nRE=HIGH（对应 C++ 初始默认状态）
    de.set_low();
    nre.set_high();

    loop {
        let cmd = SERVO_CH.receive().await;
        match cmd {
            ServoCmd::RunAction(idx) => {
                if (idx as usize) < SERVO_ACTIONS.len() {
                    debug!("[servo] run action {}", idx);
                    run_action(&mut uart, &mut de, &mut nre, SERVO_ACTIONS[idx as usize]).await;
                } else {
                    warn!("[servo] invalid action index {}", idx);
                }
            }
            ServoCmd::Dynamic { id, pos, duration } => {
                debug!("[servo] dynamic id={} pos={} dur={}", id, pos, duration);
                send_frame(
                    &mut uart,
                    &mut de,
                    &mut nre,
                    &build_servo_frame(id, pos, duration),
                )
                .await;
            }
        }
    }
}

/// 执行一条动作序列（多步骤，含步间延时）
async fn run_action(
    uart: &mut UartTx<'static, Async>,
    de: &mut Output<'static>,
    nre: &mut Output<'static>,
    steps: &[ServoStep],
) {
    for &(id, pos, dur, delay_ms) in steps {
        send_frame(uart, de, nre, &build_servo_frame(id, pos, dur)).await;
        if delay_ms > 0 {
            Timer::after(Duration::from_millis(delay_ms as u64)).await;
        }
    }
}

/// 发送单帧，包含 RS-485 双引脚方向控制时序
///
/// 对应 C++ servo_send_frame()（严格还原引脚操作顺序）:
///   DE=HIGH(PIN_01_13), nRE=LOW(PIN_01_12) → 延时2ms → 写帧 → flush → DE=LOW, nRE=HIGH
async fn send_frame(
    uart: &mut UartTx<'static, Async>,
    de: &mut Output<'static>,
    nre: &mut Output<'static>,
    frame: &[u8],
) {
    de.set_high(); // DE=1: 发送使能（对应 C++ PIN_01_13=HIGH）
    nre.set_low(); // nRE=0: 禁止接收（对应 C++ PIN_01_12=LOW）
    Timer::after(Duration::from_millis(2)).await;

    if uart.write_all(frame).await.is_err() {
        error!("[servo] UART write error");
    }
    if uart.flush_async().await.is_err() {
        error!("[servo] UART flush error");
    }

    de.set_low(); // DE=0: 禁止发送（对应 C++ PIN_01_13=LOW）
    nre.set_high(); // nRE=1: 使能接收（对应 C++ PIN_01_12=HIGH）
}
