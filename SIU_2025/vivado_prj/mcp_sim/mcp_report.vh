//=============================================================================
// MCP Simulation Report Macros
//
// Structured JSONL output for Vivado MCP simulation automation.
//
// Usage:
//   1. `include "mcp_report.vh" INSIDE module (not before module)
//   2. Call `MCP_INIT in initial block
//   3. Use `MCP_ASSERT / `MCP_SIGNAL / `MCP_LOG etc.
//   4. Call `MCP_FINISH before $finish
//
// Output: mcp_sim_report.jsonl (one JSON object per line)
//
// Conditional: Only active when MCP_SIM_REPORT is defined.
//              All macros expand to nothing otherwise (zero overhead).
//=============================================================================

`ifdef MCP_SIM_REPORT

//=============================================================================
// Internal state (testbench top-level scope)
//=============================================================================
integer _mcp_fd;
integer _mcp_test_total;
integer _mcp_test_pass;
integer _mcp_test_fail;
integer _mcp_warn_count;

//=============================================================================
// Init - must be called first in initial block
//=============================================================================
`define MCP_INIT \
    _mcp_fd = $fopen("mcp_sim_report.jsonl", "w"); \
    if (_mcp_fd == 0) begin \
        $display("MCP FATAL: Cannot open report file"); \
        $finish; \
    end \
    _mcp_test_total = 0; \
    _mcp_test_pass  = 0; \
    _mcp_test_fail  = 0; \
    _mcp_warn_count = 0; \
    $fwrite(_mcp_fd, "{\"type\":\"HEADER\",\"version\":\"1.0\",\"simulator\":\"xsim\",\"time_unit\":\"ns\"}\n");

//=============================================================================
// Assert - core test verdict
//=============================================================================
`define MCP_ASSERT(test_name, condition) \
    _mcp_test_total = _mcp_test_total + 1; \
    if (condition) begin \
        _mcp_test_pass = _mcp_test_pass + 1; \
        $fwrite(_mcp_fd, "{\"type\":\"PASS\",\"test\":\"%s\",\"time\":%0t}\n", \
                test_name, $time); \
    end else begin \
        _mcp_test_fail = _mcp_test_fail + 1; \
        $fwrite(_mcp_fd, "{\"type\":\"FAIL\",\"test\":\"%s\",\"time\":%0t}\n", \
                test_name, $time); \
    end

//=============================================================================
// Assert with expected/actual values
//=============================================================================
`define MCP_ASSERT_EQ(test_name, actual, expected) \
    _mcp_test_total = _mcp_test_total + 1; \
    if ((actual) === (expected)) begin \
        _mcp_test_pass = _mcp_test_pass + 1; \
        $fwrite(_mcp_fd, "{\"type\":\"PASS\",\"test\":\"%s\",\"time\":%0t}\n", \
                test_name, $time); \
    end else begin \
        _mcp_test_fail = _mcp_test_fail + 1; \
        $fwrite(_mcp_fd, "{\"type\":\"FAIL\",\"test\":\"%s\",\"time\":%0t,\"expected\":\"0x%0h\",\"actual\":\"0x%0h\"}\n", \
                test_name, $time, expected, actual); \
    end

//=============================================================================
// Signal sampling - record key signal values
//=============================================================================
`define MCP_SIGNAL(sig_name, value) \
    $fwrite(_mcp_fd, "{\"type\":\"SIGNAL\",\"name\":\"%s\",\"value\":\"0x%0h\",\"time\":%0t}\n", \
            sig_name, value, $time);

`define MCP_SIGNAL_DEC(sig_name, value) \
    $fwrite(_mcp_fd, "{\"type\":\"SIGNAL\",\"name\":\"%s\",\"value\":%0d,\"time\":%0t}\n", \
            sig_name, value, $time);

`define MCP_SIGNAL_BIN(sig_name, value, width) \
    $fwrite(_mcp_fd, "{\"type\":\"SIGNAL\",\"name\":\"%s\",\"value\":\"0b%0b\",\"width\":%0d,\"time\":%0t}\n", \
            sig_name, value, width, $time);

//=============================================================================
// Logging - mark test phases or record events
//=============================================================================
`define MCP_LOG(message) \
    $fwrite(_mcp_fd, "{\"type\":\"LOG\",\"msg\":\"%s\",\"time\":%0t}\n", \
            message, $time);

`define MCP_WARN(message) \
    _mcp_warn_count = _mcp_warn_count + 1; \
    $fwrite(_mcp_fd, "{\"type\":\"WARN\",\"msg\":\"%s\",\"time\":%0t}\n", \
            message, $time);

`define MCP_ERROR(message) \
    $fwrite(_mcp_fd, "{\"type\":\"ERROR\",\"msg\":\"%s\",\"time\":%0t}\n", \
            message, $time);

//=============================================================================
// Test grouping - organize test cases
//=============================================================================
`define MCP_GROUP_BEGIN(group_name) \
    $fwrite(_mcp_fd, "{\"type\":\"GROUP_BEGIN\",\"name\":\"%s\",\"time\":%0t}\n", \
            group_name, $time);

`define MCP_GROUP_END(group_name) \
    $fwrite(_mcp_fd, "{\"type\":\"GROUP_END\",\"name\":\"%s\",\"time\":%0t}\n", \
            group_name, $time);

//=============================================================================
// Waveform markers - mark key moments (for Tcl probe use)
//=============================================================================
`define MCP_MARKER(marker_name) \
    $fwrite(_mcp_fd, "{\"type\":\"MARKER\",\"name\":\"%s\",\"time\":%0t}\n", \
            marker_name, $time);

//=============================================================================
// Data trace - batch record signal changes
//=============================================================================
`define MCP_TRACE_BEGIN(trace_name, signal_names) \
    $fwrite(_mcp_fd, "{\"type\":\"TRACE_BEGIN\",\"name\":\"%s\",\"signals\":\"%s\",\"time\":%0t}\n", \
            trace_name, signal_names, $time);

`define MCP_TRACE_SAMPLE(trace_name, values) \
    $fwrite(_mcp_fd, "{\"type\":\"TRACE\",\"name\":\"%s\",\"values\":\"%s\",\"time\":%0t}\n", \
            trace_name, values, $time);

`define MCP_TRACE_END(trace_name) \
    $fwrite(_mcp_fd, "{\"type\":\"TRACE_END\",\"name\":\"%s\",\"time\":%0t}\n", \
            trace_name, $time);

//=============================================================================
// Finish - output summary and close file
//=============================================================================
`define MCP_FINISH \
    $fwrite(_mcp_fd, "{\"type\":\"SUMMARY\",\"total\":%0d,\"passed\":%0d,\"failed\":%0d,\"warnings\":%0d,\"time\":%0t}\n", \
            _mcp_test_total, _mcp_test_pass, _mcp_test_fail, _mcp_warn_count, $time); \
    $fclose(_mcp_fd);

//=============================================================================
// Conditional compile: all macros expand to nothing when disabled
//=============================================================================
`else

`define MCP_INIT
`define MCP_ASSERT(test_name, condition)
`define MCP_ASSERT_EQ(test_name, actual, expected)
`define MCP_SIGNAL(sig_name, value)
`define MCP_SIGNAL_DEC(sig_name, value)
`define MCP_SIGNAL_BIN(sig_name, value, width)
`define MCP_LOG(message)
`define MCP_WARN(message)
`define MCP_ERROR(message)
`define MCP_GROUP_BEGIN(group_name)
`define MCP_GROUP_END(group_name)
`define MCP_MARKER(marker_name)
`define MCP_TRACE_BEGIN(trace_name, signal_names)
`define MCP_TRACE_SAMPLE(trace_name, values)
`define MCP_TRACE_END(trace_name)
`define MCP_FINISH

`endif
