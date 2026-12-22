//! Flash fault injection: a reset that lands while the update hand-over
//! erases the flag sector. Not in the Renode suites (Renode erases at
//! once). What the interrupted sector holds is `Mcu::torn_erase`.

mod common;
use common::*;
use cortexsim_core::mcu::TornErase;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const FLASH_SR: u32 = 0x4002_3C0C;
const FLAG_SECTOR: u32 = 0x0800_8000;

/// Send update_fw and run until the flag sector erase is under way.
fn erase_under_way(s: &mut Sim) -> u64 {
    s.establish();
    // After the EEPROM read-out (the control task is blocked until then).
    s.host_run(2000);
    // The update line answers a poll, with the host otherwise silent.
    s.host_silent(true);
    let now = s.host_now();
    s.host_wait_line("get_down", 2000, Some(now)).unwrap();
    s.host_write_raw("down update_fw");
    for ms in 0..2000 {
        s.run_ms(1);
        if s.read32(FLASH_SR) & (1 << 16) != 0 {
            return ms;
        }
    }
    panic!("no flash erase within 2 s of update_fw");
}

fn sector(s: &Sim) -> Vec<u32> {
    (0..0x1000).map(|i| s.read32(FLAG_SECTOR + 4 * i)).collect()
}

#[test]
fn the_flag_erase_takes_the_x8_time() {
    let Some(mut s) = prepare_link(SIM) else { return };
    erase_under_way(&mut s);
    // The firmware erases with PSIZE x8: 400 ms typical for 16 KiB.
    assert_eq!((s.read32(0x4002_3C10) >> 8) & 3, 0, "PSIZE x8");
    let mut ms = 0;
    while s.read32(FLASH_SR) & (1 << 16) != 0 {
        s.run_ms(1);
        ms += 1;
        assert!(ms < 1000, "erase still busy after 1 s");
    }
    assert!((399..=401).contains(&ms), "erase busy for {ms} ms");
}

#[test]
fn a_reset_during_the_flag_erase_leaves_the_sector_torn() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.mcu.load(&[0xA5; 0x4000], FLAG_SECTOR);
    erase_under_way(&mut s);
    s.run_ms(100);
    s.b.pin_reset();
    assert_eq!(s.b.mcu.torn_erases, 1);
    let words = sector(&s);
    let erased = words.iter().filter(|&&w| w == 0xFFFF_FFFF).count();
    // A quarter of the 400 ms erase, from the sector start.
    assert!((0x3F0..=0x410).contains(&erased), "{erased} words erased");
    assert_eq!(words[0], 0xFFFF_FFFF, "flag byte erased, never programmed");
    assert_eq!(*words.last().unwrap(), 0xA5A5_A5A5, "end of the sector untouched");
    // The core waits after a reset (no loader): nothing more happens.
    s.run_ms(1500);
    let causes: Vec<&str> = s.b.reset_log.iter().map(|r| r.1).collect();
    assert_eq!(causes, ["NRST"]);
}

#[test]
fn an_untouched_torn_erase_keeps_the_old_sector() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.mcu.torn_erase = TornErase::Untouched;
    s.b.mcu.load(&[0xA5; 0x4000], FLAG_SECTOR);
    erase_under_way(&mut s);
    s.run_ms(100);
    s.b.pin_reset();
    assert!(sector(&s).iter().all(|&w| w == 0xA5A5_A5A5));
}
