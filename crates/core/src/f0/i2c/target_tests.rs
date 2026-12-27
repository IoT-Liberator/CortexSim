//! Exercise the peripheral through MMIO and the public I2C peer interface.
use crate::cpu::Memory;
use crate::f0::testkit::*;

const I2C1: u32 = 0x4000_5400;
const I2C2: u32 = 0x4000_5800;
const OAEN: u32 = 1 << 15;

#[test]
fn own_address_enable_does_not_change_controller_operation() {
    let mut m = clocked();
    assert_eq!(r(&m, I2C2 + 8), 0);
    w(&m, I2C2 + 8, 0);
    w(&m, I2C2 + 8, OAEN);
    assert_eq!(r(&m, I2C2 + 8), OAEN);
    assert!(!m.sys.p.i2c_inject_start(&m.sys, 2, 0, false));
    w(&m, I2C2, 1);
    // A controller does not answer its own START, even at its own address.
    w(&m, I2C2 + 4, (1 << 25) | (1 << 13));
    run(&mut m, 128);
    assert_eq!(r(&m, I2C2 + 0x18), 0x31, "NACKF, STOPF, TXE");
    assert_clean(&m);
}

#[test]
fn target_stretches_at_address_until_software_clears_addr() {
    for (channel, base, irq) in [(1, I2C1, 23), (2, I2C2, 24)] {
        let m = clocked();
        let sys = &m.sys;
        w(&m, base + 8, OAEN | (0x4d << 1));
        w(&m, base, 1 | (1 << 3));
        assert!(!sys.p.i2c_inject_start(sys, channel, 0x4e, false));
        assert!(sys.p.i2c_inject_start(sys, channel, 0x4d, false));
        assert_eq!(r(&m, base + 0x18), (0x4d << 17) | 0x8009);
        assert!(pending(&m, irq));
        assert!(!sys.p.i2c_inject_stop(sys, channel));
        assert!(!sys.p.i2c_inject_start(sys, channel, 0x4d, true));
        assert_eq!(r(&m, base + 0x18), (0x4d << 17) | 0x8009);
        assert!(!sys.p.i2c_inject_write(sys, channel, 0x81));
        w(&m, base + 0x1c, 1 << 3);
        assert!(sys.p.i2c_inject_write(sys, channel, 0x82));
        assert_eq!(r(&m, base + 0x18) & 0xffff, 0x8005);
        assert_eq!(r(&m, base + 0x24), 0x82);
        assert!(sys.p.i2c_inject_stop(sys, channel));
        assert_eq!(r(&m, base + 0x18) & 0xffff, 0x21);
        assert_clean(&m);
    }
}

#[test]
fn an_enabled_address_is_protected_until_disabled() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2, 1);
    // Bits 9, 8 and 0 do not participate in a 7-bit OA1 match.
    w(&m, I2C2 + 8, OAEN | 0x301 | (0x4d << 1));
    w(&m, I2C2 + 8, OAEN | (0x22 << 1));
    assert!(!sys.p.i2c_inject_start(sys, 2, 0x22, true));
    assert!(!sys.p.i2c_inject_start(sys, 2, 0x14d, true));
    assert!(sys.p.i2c_inject_start(sys, 2, 0x4d, true));
    w(&m, I2C2, 0);
    assert_eq!(r(&m, I2C2 + 0x18), 1, "PE clears the transfer flags");
    assert_eq!(r(&m, I2C2 + 8), OAEN | 0x39b);
    assert!(!sys.p.i2c_inject_stop(sys, 2));
    w(&m, I2C2 + 8, 0);
    w(&m, I2C2, 1);
    assert!(!sys.p.i2c_inject_start(sys, 2, 0x4d, true));
    w(&m, I2C2 + 8, OAEN | (0x22 << 1));
    w(&m, RCC_APB1ENR, 0);
    assert!(!sys.p.i2c_inject_start(sys, 2, 0x22, true));
    w(&m, RCC_APB1ENR, 1 << 22);
    assert!(sys.p.i2c_inject_start(sys, 2, 0x22, true));
    assert_clean(&m);
}

#[test]
fn secondary_address_masks_exclude_reserved_ranges() {
    for bits in 0..=7 {
        let m = clocked();
        let sys = &m.sys;
        w(&m, I2C1 + 12, OAEN | (bits << 8) | (0x54 << 1));
        w(&m, I2C1, 1);
        for address in 0..=0x7f {
            let expected = (8..0x78).contains(&address) && address >> bits == 0x54 >> bits;
            let matched = sys.p.i2c_inject_start(sys, 1, address, false);
            assert_eq!(matched, expected, "mask {bits}, address {address}");
            if matched {
                assert_eq!(r(&m, I2C1 + 0x18) >> 17, u32::from(address));
                w(&m, I2C1 + 0x1c, 1 << 3);
                assert!(sys.p.i2c_inject_stop(sys, 1));
                w(&m, I2C1 + 0x1c, 1 << 5);
            }
        }
        // Explicit reserved addresses remain valid for the primary comparator.
        w(&m, I2C1 + 8, OAEN | (0x7f << 1));
        assert!(sys.p.i2c_inject_start(sys, 1, 0x7f, false));
        assert_clean(&m);
    }
}

#[test]
fn repeated_start_changes_direction_without_a_stop_and_handles_preloaded_data() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2 + 8, OAEN | 0xa0);
    w(&m, I2C2, 1 | (1 << 4)); // NACK interrupt
    assert!(sys.p.i2c_inject_start(sys, 2, 0x50, false));
    w(&m, I2C2 + 0x1c, 8);
    assert!(sys.p.i2c_inject_write(sys, 2, 0x12));
    assert!(!sys.p.i2c_inject_write(sys, 2, 0x34));
    assert_eq!(r(&m, I2C2 + 0x24), 0x12);
    w(&m, I2C2 + 0x28, 0x56);
    assert!(sys.p.i2c_inject_start(sys, 2, 0x50, true));
    assert_eq!(r(&m, I2C2 + 0x18), (0x50 << 17) | 0x18008);
    assert_eq!(sys.p.i2c_inject_read(sys, 2), None);
    w(&m, I2C2 + 0x1c, 8);
    assert_eq!(sys.p.i2c_inject_read(sys, 2), Some(0x56));
    assert_eq!(sys.p.i2c_inject_read(sys, 2), None);
    assert_eq!(r(&m, I2C2 + 0x18) & 3, 3, "TXE and TXIS");
    w(&m, I2C2 + 0x28, 0x78);
    assert_eq!(sys.p.i2c_inject_read(sys, 2), Some(0x78));
    assert!(!pending(&m, 24));
    assert!(sys.p.i2c_inject_stop(sys, 2));
    assert!(pending(&m, 24));
    assert_eq!(r(&m, I2C2 + 0x18) & 0xffff, 0x31);
    w(&m, I2C2 + 0x1c, 0x30);
    assert_eq!(r(&m, I2C2 + 0x18) & 0xffff, 1);
    assert_clean(&m);
}

#[test]
fn target_nack_is_consumed_once_and_is_not_a_received_nack() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2 + 8, OAEN | 0x3c);
    w(&m, I2C2, 1);
    assert!(sys.p.i2c_inject_start(sys, 2, 0x1e, false));
    w(&m, I2C2 + 0x1c, 8);
    w(&m, I2C2 + 4, 1 << 15);
    w(&m, I2C2 + 4, 0);
    assert_eq!(r(&m, I2C2 + 4), 1 << 15);
    assert!(!sys.p.i2c_inject_write(sys, 2, 0x38));
    assert_eq!(r(&m, I2C2 + 4), 0);
    assert_eq!(r(&m, I2C2 + 0x18) & 0x14, 4, "RXNE without NACKF");
    assert_eq!(r(&m, I2C2 + 0x24), 0x38);
    assert!(!sys.p.i2c_inject_write(sys, 2, 0x42));
    assert!(sys.p.i2c_inject_start(sys, 2, 0x1e, false));
    w(&m, I2C2 + 0x1c, 8);
    assert!(sys.p.i2c_inject_write(sys, 2, 0x41));
    assert!(sys.p.i2c_inject_stop(sys, 2));
    assert_eq!(r(&m, I2C2 + 0x24), 0x41);
    assert_clean(&m);
}

#[test]
fn target_dma_services_the_selected_direction() {
    let mut m = clocked();
    let tx = 0x4002_0044; // DMA1 channel 4
    let rx = 0x4002_0058; // DMA1 channel 5
    let mem = 0x2000_0100;
    for (channel, register, direction) in [(rx, 0x24, 0), (tx, 0x28, 1 << 4)] {
        w(&m, channel + 4, 1);
        w(&m, channel + 8, I2C2 + register);
        w(&m, channel + 12, mem);
        w(&m, channel, direction | 1);
    }
    w(&m, I2C2 + 8, OAEN | 0x3c);
    w(&m, I2C2, 1 | (3 << 14));
    assert!(m.sys.p.i2c_inject_start(&m.sys, 2, 0x1e, false));
    w(&m, I2C2 + 0x1c, 8);
    assert!(m.sys.p.i2c_inject_write(&m.sys, 2, 0xc3));
    run(&mut m, 30);
    assert_eq!(m.mem.read8(mem), 0xc3);
    assert_eq!((r(&m, rx + 4), r(&m, tx + 4)), (0, 1));
    assert!(m.sys.p.i2c_inject_start(&m.sys, 2, 0x1e, true));
    w(&m, I2C2 + 0x1c, 8);
    run(&mut m, 30);
    assert_eq!(r(&m, tx + 4), 0);
    assert_eq!(m.sys.p.i2c_inject_read(&m.sys, 2), Some(0xc3));
    assert!(m.sys.p.i2c_inject_stop(&m.sys, 2));
    assert_clean(&m);
}

#[test]
fn unsupported_addressing_and_transfer_modes_stay_strict() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2 + 8, OAEN | (1 << 10) | 0x3c);
    w(&m, I2C2, 1);
    assert!(!sys.p.i2c_inject_start(sys, 2, 0x1e, false));
    w(&m, I2C2 + 12, OAEN | 1); // reserved
    w(&m, I2C2, 1 << 16); // slave byte control
    w(&m, I2C2, 1 << 17); // no clock stretching
    w(&m, I2C2, 1 << 19); // general call
    w(&m, I2C2 + 4, 1 << 11); // 10-bit controller
    assert_eq!(
        errors(&m),
        [I2C2 + 8, I2C2 + 12, I2C2, I2C2, I2C2, I2C2 + 4]
    );
}

#[test]
fn flushing_a_preloaded_byte_requests_fresh_data_until_the_peer_reads() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2 + 8, OAEN | 0x94);
    w(&m, I2C2, 1 | (1 << 1));
    w(&m, I2C2 + 0x28, 0x44);
    assert!(sys.p.i2c_inject_start(sys, 2, 0x4a, true));
    w(&m, I2C2 + 0x18, 1); // flush an old TXDR while the address stretches
    assert!(!pending(&m, 24));
    w(&m, I2C2 + 0x1c, 8);
    assert!(pending(&m, 24));
    assert_eq!(sys.p.i2c_inject_read(sys, 2), None);
    w(&m, I2C2 + 0x28, 0x49);
    assert!(!pending(&m, 24));
    w(&m, I2C2 + 0x18, 1); // still transmitting after ADDRCF, request a replacement
    assert!(pending(&m, 24));
    w(&m, I2C2 + 0x28, 0x55);
    assert!(!pending(&m, 24));
    assert_eq!(sys.p.i2c_inject_read(sys, 2), Some(0x55));
    assert!(sys.p.i2c_inject_start(sys, 2, 0x4a, false));
    assert_eq!(
        r(&m, I2C2 + 0x18) & 0x1_ffff,
        0x8019,
        "ADDR and NACKF without STOPF"
    );
    w(&m, I2C2 + 0x1c, 0x18);
    assert!(sys.p.i2c_inject_write(sys, 2, 0x80));
    assert!(sys.p.i2c_inject_stop(sys, 2));
    assert_clean(&m);
}

#[test]
fn a_new_address_ends_the_previous_selection_even_if_nobody_matches() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C1 + 8, OAEN | 0x94);
    w(&m, I2C1, 1);
    assert!(sys.p.i2c_inject_start(sys, 1, 0x4a, false));
    w(&m, I2C1 + 0x1c, 8);
    assert!(!sys.p.i2c_inject_start(sys, 1, 0x49, false));
    assert!(!sys.p.i2c_inject_write(sys, 1, 0x44));
    assert_eq!(r(&m, I2C1 + 0x18) & 0xffff, 0x8001);
    assert!(sys.p.i2c_inject_stop(sys, 1));
    assert_eq!(r(&m, I2C1 + 0x18) & 0xffff, 0x21);
    assert_clean(&m);
}

#[test]
fn concurrent_controller_requests_are_diagnosed_without_losing_the_target_transfer() {
    let m = clocked();
    let sys = &m.sys;
    w(&m, I2C2 + 8, OAEN | 0xa0);
    w(&m, I2C2, 1);
    assert!(sys.p.i2c_inject_start(sys, 2, 0x50, false));
    w(&m, I2C2 + 0x1c, 8);
    w(&m, I2C2 + 4, (1 << 13) | 0x88);
    assert_eq!(errors(&m), [I2C2 + 4]);
    assert!(sys.p.i2c_inject_write(sys, 2, 0x66));
    assert_eq!(r(&m, I2C2 + 0x24), 0x66);
    assert!(sys.p.i2c_inject_stop(sys, 2));
}
