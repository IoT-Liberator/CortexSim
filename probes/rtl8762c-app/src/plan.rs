//! What the application and its test agree on. Every address in the ROM and
//! every place shared with it is invented.

pub const IMAGE: u32 = 0x0081_0000;
/// Results, 32-bit words.
pub const REPORT: u32 = 0x0020_B000;

/// Function pointers the boot code follows, and a flag it sets.
pub const HOOK_START: u32 = 0x0020_1000;
pub const HOOK_MAIN: u32 = 0x0020_1004;
pub const BOOT_FLAG: u32 = 0x0020_1008;
/// The unused entry of the RAM vector table.
pub const UNUSED_VECTOR: u32 = 0x0003_0F01;

pub const FUNCTIONS: [(&str, u32); 26] = [
    ("copy_bytes", 0x3_0000),
    ("zero_fill", 0x3_0020),
    ("trace_log", 0x3_0040),
    ("boot_mode_query", 0x3_0060),
    ("irq_configure", 0x3_0080),
    ("pad_configure", 0x3_00A0),
    ("pin_function_select", 0x3_00C0),
    ("flash_read", 0x3_00E0),
    ("flash_write", 0x3_0100),
    ("nv_load", 0x3_0120),
    ("nv_store", 0x3_0140),
    ("task_create", 0x3_0160),
    ("scheduler_start", 0x3_0180),
    ("queue_create", 0x3_01A0),
    ("queue_send", 0x3_01C0),
    ("queue_receive", 0x3_01E0),
    ("semaphore_create", 0x3_0200),
    ("semaphore_take", 0x3_0220),
    ("semaphore_give", 0x3_0240),
    ("delay", 0x3_0260),
    ("read_16_bytes_entropy_or_id", 0x3_0280),
    ("timer_create", 0x3_02C0),
    ("timer_start", 0x3_02E0),
    // Names a table may have for functions nobody has named yet.
    ("nameless_1", 0x3_0300),
    ("nameless_2", 0x3_0320),
    // Has no stand-in: the test answers it from the profile. More than
    // 8 MiB below the image, which makes the call's encoding a rare one.
    ("made_up", 0x1000),
];

// Result slots.
pub const STATE_FIRST: u32 = 0;
pub const STATE_AFTER: u32 = 1;
pub const BOOTS: u32 = 2;
pub const MADE_UP: u32 = 3;
pub const ITEMS: u32 = 4;
pub const ITEM_SUM: u32 = 5;
pub const DELAY_TICKS: u32 = 6;
pub const TAKE_TIMEOUT: u32 = 7;
pub const TIMEOUT_TICKS: u32 = 8;
pub const FLOAT_ERRORS: u32 = 9;
pub const PING: u32 = 10;
pub const EMPTY: u32 = 11;
pub const FULL: u32 = 12;
pub const FRAMES: u32 = 13;
pub const REFUSED_WAIT: u32 = 14;
pub const DMA_BLOCKS: u32 = 15;
pub const TIMER_RUNS: u32 = 16;
pub const SERVICE_NUMBER: u32 = 17;
pub const MEMORY: u32 = 18;
pub const NEVER_STORED: u32 = 19;
/// Address of the function the host calls, and what it got.
pub const CALLBACK: u32 = 20;
pub const CALLED_WITH: u32 = 21;
