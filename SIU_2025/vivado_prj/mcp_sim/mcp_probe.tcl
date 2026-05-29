# MCP Probe Script (auto-generated)
proc _to_ps {t} {
    if {[regexp {^(\d+(?:\.\d+)?)\s*(fs|ps|ns|us|ms)$} $t -> val unit]} {
    } elseif {[regexp {^(\d+(?:\.\d+)?)(fs|ps|ns|us|ms)$} $t -> val unit]} {
    } else { return 0.0 }
    switch -- $unit {
        fs { return [expr {$val / 1000.0}] }
        ps { return [expr {$val * 1.0}] }
        ns { return [expr {$val * 1000.0}] }
        us { return [expr {$val * 1000000.0}] }
        ms { return [expr {$val * 1000000000.0}] }
    }
}

# Phase 1: determine simulation natural end time
run all
set _sim_end_ps [_to_ps [current_time]]
restart

set pfd [open mcp_probe_result.txt w]
set signals [list {/SW8_ADDR} {/dut/cont_mode} {/dut/acq_state} {/dut/wait_cnt} {/dut/cont_vm_clean_active} {/dut/cont_vm_clean_count} {/dut/cont_mux_presettled} {/CNV_ADC} {/A_BUSY_SCKOUT}]
set max 2000
set n 0
set _end_ps [expr {min($_sim_end_ps, 40000000.0)}]


# Path normalizer for comparison
proc _norm_path {p} {
    regsub -all {\\} $p {} p
    regsub -all {\s+} $p {} p
    regsub -all {\.} $p {/} p
    return [string trimleft $p "/"]
}

# Resolve signal paths
set resolved_signals {}
set _need_resolve 0
foreach sig $signals {
    if {[catch {get_value $sig}]} { set _need_resolve 1; break }
}
set _all_objs {}
if {$_need_resolve} {
    catch {set _all_objs [get_objects -r /*]}
}
foreach sig $signals {
    if {![catch {get_value $sig}]} {
        lappend resolved_signals $sig
        continue
    }
    # Normalized suffix match
    set _norm_sig [_norm_path $sig]
    set _norm_len [string length $_norm_sig]
    set _found 0
    foreach _obj $_all_objs {
        set _norm_obj [_norm_path $_obj]
        set _obj_len [string length $_norm_obj]
        if {$_obj_len >= $_norm_len} {
            set _suffix [string range $_norm_obj end-[expr {$_norm_len-1}] end]
            if {[string equal $_suffix $_norm_sig]} {
                if {![catch {get_value $_obj}]} {
                    lappend resolved_signals $_obj
                    set _found 1
                    break
                }
            }
        }
    }
    if {!$_found} { lappend resolved_signals $sig }
}
set signals $resolved_signals

# Capture first sample
set t [current_time]
set row $t
foreach sig $signals {
    if {[catch {set v [get_value -radix unsigned $sig]}]} {set v "?"}
    append row "\t$v"
}
puts $pfd $row
incr n

# Sample loop
while {$n < $max} {
    run 10ns
    set _cur_ps [_to_ps [current_time]]
    if {$_cur_ps > $_end_ps} break
    set t [current_time]
    set row $t
    foreach sig $signals {
        if {[catch {set v [get_value -radix unsigned $sig]}]} {set v "?"}
        append row "\t$v"
    }
    puts $pfd $row
    incr n
}

# Footer
puts $pfd "###END [current_time] $n"
close $pfd
quit