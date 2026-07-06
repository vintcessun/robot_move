/// 跨任务通信通道
///
/// 移植自 C++ 项目中的 StreamBuffer 和 callback 机制，
/// 在 Embassy 异步环境中使用 Channel 替代 FreeRTOS StreamBuffer。
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

/// 舵机命令枚举，对应 C++ ControllerTask 中对舵机的两种调用方式
#[derive(Clone, Copy)]
pub enum ServoCmd {
    /// 执行预设动作序列（索引 0-15）
    RunAction(u8),
    /// 动态舵机命令（id, 位置, 持续时间ms）
    Dynamic { id: u8, pos: u16, duration: u16 },
}

/// 舵机命令通道（容量 8）
pub static SERVO_CH: Channel<CriticalSectionRawMutex, ServoCmd, 8> = Channel::new();

/// 语音播报命令通道（容量 4），对应 audio_task->send_cmd(code)
pub static AUDIO_CH: Channel<CriticalSectionRawMutex, u8, 4> = Channel::new();

/// 摄像头 IP 通道（容量 1）
/// 摄像头任务查询到 IP 后写入，控制器任务读取并转发给 TCP 服务器
/// 对应 C++ init_camera(controller) → controller->send({0x04, ip...})
pub static CAMERA_IP_CH: Channel<CriticalSectionRawMutex, [u8; 4], 1> = Channel::new();
