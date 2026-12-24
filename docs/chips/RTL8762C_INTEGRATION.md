# Running an RTL8762C application in a board simulator

For a host that puts the chip on a board: the wires, the time, what must be
supplied from outside and what is assumed. The chip model itself is described
in [RTL8762C.md](RTL8762C.md). **Nothing was checked on silicon.**

## What you supply

| Item | Where it comes from |
|---|---|
| Image | from the chip's own 1 KiB header on; cut off any update container |
| Flash address | where the image belongs |
| ROM table | text file, `0xADDRESS name` per line; what follows the name is ignored |
| Profile | text file, see below |
| Stored data | bytes from `App::nv()` of an earlier run, or none |

ROM table and profile say what is private to a ROM or an application. Keep
them, and images, out of this repository.

```rust
use cortexsim_core::mcu::Stop;
use cortexsim_core::rtl8762c::{app::{App, Profile}, rom::RomTable};

let table = RomTable::load(&table_path, 0x6_0000)?;
let profile = Profile::parse(&std::fs::read_to_string(&profile_path)?)?;
let mut ble = App::new(&image, flash_address, &table, &profile, stored)?; // ImageError

loop {
    now += 1_000_000;                       // host time, ns
    ble.uart_send(now, &bytes_for_the_chip);
    match ble.run_until(now) {
        Stop::Reached => {}
        stop => { report(stop); break }     // it cannot go on
    }
    for (ns, byte) in ble.uart_take() { /* to the other processor */ }
    for (ns, pin, level) in ble.pins_take() { /* output changed */ }
}
```

`App` is not `Send`: create and use it on one thread. The same input gives the
same run, bit for bit.

## Interface

| Call | Meaning |
|---|---|
| `run_until(ns)` | run to this host time; also passes time while in reset |
| `uart_send(ns, bytes)` | start bits from `ns` on, one after the other at the chip's own rate |
| `uart_take()` | bytes sent, with the end of each stop bit; may lie slightly ahead of `ns()` |
| `uart_baud()` | rate the chip has set, 0 while off. **Compare it with the other end's**: a mismatch is not detected |
| `drive(gpio, level)`, `level(gpio)`, `pins_take()` | GPIO by number of the block, not by package pin |
| `pads()` | pad set-up and functions chosen through ROM, by the application's numbering |
| `set_reset(true/false)` | reset line. Letting go boots again: flash and stored data stay, RAM is cleared, bytes in flight are lost |
| `nv()` | stored-data area; save it to keep it across runs |
| `call(function, args)` | have the ROM's own task call a function of the application with up to four values, as the Bluetooth stack or a driver would |
| `post(queue, item)` | put an item into the application's n-th queue, as the Bluetooth stack would |
| `mcu`, `os` | the machine and the kernel stand-in, for inspection |

**Wake-up lines.** There is no low-power mode here, so the chip never sleeps
deeply and needs no waking. A wake line is an ordinary GPIO input. The
application's low-power functions are accepted and never called.

**Bluetooth.** Not modelled. Its ROM functions stop the run unless the
profile answers them.

## Profile

```text
stack 0x202C00            # main stack at the start (required)
heap 0x20C000 0x214000    # RAM for task stacks (required)
hook 0x201000             # after the entry function: call the function whose
hook 0x201004             #   address the application stored here, in order
ram8 0x201008 1           # RAM as the boot code leaves it (ram8/ram16/ram32)
default_vector 0x30F01    # unused entries of the RAM vector table
irq_record 0 1 2          # byte offsets: line, priority, enable
tick_ms 1                 # kernel tick
seed 1                    # random stand-ins; same seed, same run
nv 1024                   # size of the stored-data area
returns nv_store 0        # what a stand-in returns on success
bind unknown_1 timer_create     # serve this function with that stand-in
call 500 0x810501 1 2     # 500 ms after the scheduler starts, call this
                          #   function of the application with these values
post 500 0 1 0 0 0        # 500 ms after the scheduler starts, put an item of
                          #   these bytes into the application's first queue
stub some_function 0      # answer it with this, do nothing
```

The numbers above are invented. `stub` is a way to look further, not a
model: every one used is listed in `Os::stubbed` and in the run report.

## Start

1. The image goes into flash. Its header names a function or, if the address
   is right behind the header, a vector table.
2. The entry function is called on `stack`.
3. Each `hook` in turn is followed. One of them starts the scheduler.
4. If the last returns without that, the run stops and says so.

## Functions with a stand-in

`copy_bytes`, `copy_bytes_alt`, `zero_fill`, `zero_fill_alt`,
`move_vector_table_to`, `irq_configure`, `pad_configure`,
`pin_function_select`, `flash_read`, `flash_write`, `nv_load`, `nv_store`,
`task_create`, `scheduler_start`, `queue_create`, `queue_send`,
`queue_receive`, `semaphore_create`, `semaphore_take`, `semaphore_give`,
`delay`, `timer_create`, `timer_start`, `timer_stop`, `memory_allocate`.

Timer callbacks and `call` run in a service task above every task of the
application; they may not wait for long. A function whose name in the table
says nothing gets its stand-in through `bind`.

These do less than their name says:

| Name | Here |
|---|---|
| `trace_log`, `text_log`, `trace_register_string` | nothing, return 0 |
| `register_low_power_hook`, `register_low_power_veto` | nothing, return 0 |
| `service_add` | writes a service number, counting from 1, to the first argument; the service itself goes nowhere |
| `boot_mode_query` | always 0, the normal start |
| `read_16_bytes_entropy_or_id`, `random_or_counter` | repeatable numbers from `seed` |

Any other function stops the run with its address, name and caller.

## Assumptions to confirm

- Times passed to the kernel are milliseconds; the tick is 1 ms.
- Stack sizes are bytes. A larger priority number is more urgent. Tasks of
  equal priority do not take turns.
- Kernel functions return 1 on success and 0 otherwise; flash and stored-data
  functions return 0.
- A load of stored data that is all 0xFF counts as never stored: it returns 1
  and leaves the buffer alone (FW: applications test this).
- ROM functions take one cycle, copies one cycle a byte.
- UART: see the list in `crates/core/src/rtl8762c/uart.rs`. The quiet time
  that ends a message (two frames) is the one most likely to matter.
- The service task has 4 KiB of stack and is more urgent than the application.
- A timer may be named by its handle or by the variable that holds it.

## Trying an image

```bash
cargo run --release -p cortexsim-run --bin cortexsim-rtl8762c -- --image FILE --at 0xADDRESS --skip 0 --rom-table TABLE --profile PROFILE --ms 1000
```

`--skip` (hexadecimal) leaves out bytes in front of the chip's header. The
output holds the stop reason, addresses, kinds of access, names from the
table, counts and times. It holds no instruction, register or memory
contents, no text of the image and no file path. `--continue` goes on after
unmodelled registers to list more of them; what follows may then differ from
the chip. A missing ROM function always ends the run.
