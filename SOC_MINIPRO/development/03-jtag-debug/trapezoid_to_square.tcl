# Load this file in System Console with source.
# Run gbf_trapezoid, arm Signal Tap, then run gbf_square.

proc gbf_trapezoid {} {
    global gbf_master
    set masters [get_service_paths master]
    if {[llength $masters] != 1} {
        error "Expected one JTAG master. Found: $masters"
    }
    if {![info exists gbf_master]} {
        set gbf_master [claim_service master [lindex $masters 0] gbf_debug]
    }

    master_write_8 $gbf_master 0x00 {
        0x04 0x80 0xFD 0x08 0x00 0x00 0xA0 0x00
        0x04 0x80 0x02 0x08 0x00 0x00 0xA0 0x00
    }
    master_write_8 $gbf_master 0x10 {0x00}
}

proc gbf_square {} {
    global gbf_master
    if {![info exists gbf_master]} {
        error "Run gbf_trapezoid and arm Signal Tap first."
    }

    master_write_8 $gbf_master 0x00 {
        0x0B 0x80 0xFD 0x01 0x00 0x00 0x00 0x05
        0x0B 0x80 0x02 0x01 0x00 0x00 0x00 0x05
    }
    master_write_8 $gbf_master 0x10 {0x00}
    close_service master $gbf_master
    unset gbf_master
}
