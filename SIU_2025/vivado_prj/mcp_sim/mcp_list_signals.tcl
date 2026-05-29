# MCP List Signals Script (auto-generated)
set rfd [open mcp_signals_result.txt w]
set max_count 50
set n 0
set objs {}

# Try get_objects with pattern
if {![catch {set objs [get_objects /*]}]} {
    # Direct match succeeded
}

# Write each signal (filter out _mcp_* internal variables)
foreach obj $objs {
    if {$n >= $max_count} break
    set name [lindex [split $obj "/"] end]
    if {[string match "_mcp_*" $name]} continue
    puts $rfd $obj
    incr n
}

# Write empty marker if no signals found
if {$n == 0} {
    puts $rfd "###EMPTY"
}

close $rfd
quit