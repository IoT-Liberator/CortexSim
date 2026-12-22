//! sim/renode/tests/update.robot: service 91's image description and the
//! stock update path (`down update_fw`: stop, flag, reset).

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
// mcu/boards/board-3h/src/update_entry.rs.
const FLAG: u32 = 0x0800_8000;
const SECTOR2_END: u32 = 0x0800_BFFF;
const OUTSIDE: [u32; 4] = [0x0800_0000, 0x0800_3FFC, 0x0800_4000, 0x0800_7FFF];

fn read_slot_samples(s: &Sim) -> Vec<u8> {
    [0x0800_C000u32, 0x0800_C200].iter().flat_map(|&b| (0..16).map(move |o| b + o)).map(|a| s.read8(a)).collect()
}

fn is_image(v: &str) -> bool {
    // "\d+,[0-9a-f]{8}"
    let Some(v) = v.strip_prefix('"').and_then(|v| v.strip_suffix('"')) else { return false };
    let Some((len, crc)) = v.split_once(',') else { return false };
    !len.is_empty()
        && len.bytes().all(|b| b.is_ascii_digit())
        && crc.len() == 8
        && crc.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

#[test]
fn the_running_image_is_described_on_service_91() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let version = s.host_get(91, 5);
    assert!(is_version(&version), "update: 91:5 is {version}");
    let image = s.host_get(91, 4);
    assert!(image == "-4004" || is_image(&image), "update: 91:4 is {image}");
}

#[test]
fn miio_update_fw_stops_the_fan_writes_only_the_flag_and_resets() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // The robot answers every 10 ms in this test ("Host Run 10 10").
    s.b.opts.host_step_ms = 10;
    for a in OUTSIDE {
        s.write8(a, 0x5A);
    }
    s.write8(FLAG, 0x00);
    s.write8(0x0800_8001, 0x5A);
    s.write8(SECTOR2_END, 0x5A);
    let before = read_slot_samples(&s);
    s.establish();
    s.host_set(2, 5, "3");
    s.host_set(2, 4, "3");
    s.wait_for_link_clock(1600, 1500, "update: fan did not reach 1600");
    // A counted attempt (record word for one, boot_attempt.rs): only a
    // verified flag clears it.
    s.write32(0x2003_FFF0, 0xB07A_01FE);
    s.b.host.poll_update = true;
    let asked = s.host_now();
    s.host_wait_line("get_down", 1000, Some(asked)).unwrap();
    let mut stopped = None;
    for elapsed in (10..300).step_by(10) {
        s.host_run(10);
        if s.clock() == 0 {
            stopped = Some(elapsed);
            break;
        }
    }
    assert!(stopped.is_some(), "update: fan not stopped after update_fw");
    // The hand-over waits for the standstill (500 ms quiet), at most
    // MIIO_UPDATE_STOP_MAX_MS.
    let mut flagged = None;
    for elapsed in (10..1500).step_by(10) {
        s.host_run(10);
        if s.read8(FLAG) == 1 {
            flagged = Some(elapsed);
            break;
        }
    }
    let flagged = flagged.expect("update: flag byte not programmed");
    // The flag sector's erase, which takes no time in Renode, comes after the
    // wait and must not stand in for it.
    let erase_ms = cortexsim_core::f4::flash::erase_us(2, 0) / 1000;
    assert!(flagged >= 400 + erase_ms, "update: hand-over before standstill ({flagged} ms after the stop)");
    let answered = s.host_now();
    s.host_run(1000);
    let lines = s.b.host.lines_since("", answered);
    let all = s.b.host.lines_since("", asked);
    assert!(lines.is_empty(), "update: the application spoke after update_fw: {lines:?} ({answered} ms; all since the request: {all:?})");
    assert_eq!(s.read8(FLAG), 1, "update: flag byte not programmed");
    for a in [0x0800_8001, SECTOR2_END] {
        assert_eq!(s.read8(a), 0xFF, "update: flag sector not erased");
    }
    for a in OUTSIDE {
        assert_eq!(s.read8(a), 0x5A, "update: flash outside the flag sector changed");
    }
    assert_eq!(before, read_slot_samples(&s), "update: flash outside the flag sector changed");
    s.reset_should_have_been_requested("update: no system reset after update_fw");
    assert_eq!(s.read32(0x2003_FFF0), 0xB07A_00FF, "update: attempts not cleared after a verified flag");
}

#[test]
fn the_same_path_works_for_a_host_that_never_probed_service_91() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.write8(FLAG, 0x00);
    s.host_wait_line("get_down", 4000, Some(0)).unwrap();
    s.wait_for_link_clock(1000, 3000, "update: auto fan did not start");
    s.b.host.poll_update = true;
    // Renode erases the flag sector at once; the part takes up to 400 ms
    // (16 KiB sector, x8), and so does this flash model. The robot's
    // 1500 ms is the budget without the erase (RENODE_COMPARISON.md).
    let erase_ms = cortexsim_core::f4::flash::erase_us(2, 0) / 1000;
    s.host_run(1500 + erase_ms);
    assert_eq!(s.clock(), 0, "update: fan running after update_fw");
    assert_eq!(s.read8(FLAG), 1, "update: flag byte not programmed");
    s.reset_should_have_been_requested("update: no system reset after update_fw");
}

