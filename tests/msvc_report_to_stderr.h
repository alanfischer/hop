#pragma once

// Force-included into every test on MSVC (tests/CMakeLists.txt). A Debug build's
// failed assert() or abort() otherwise opens an Abort/Retry/Ignore dialog, which on a
// CI runner nobody answers: the test waits until the job's time runs out, and its
// message is never seen. This sends both reports to stderr and lets the test exit.

#if defined(_MSC_VER)
#include <crtdbg.h>
#include <cstdlib>

namespace hop_tests {
struct report_to_stderr {
	report_to_stderr() {
		_set_error_mode(_OUT_TO_STDERR);
		_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
		_CrtSetReportMode(_CRT_WARN, _CRTDBG_MODE_FILE);
		_CrtSetReportFile(_CRT_WARN, _CRTDBG_FILE_STDERR);
		_CrtSetReportMode(_CRT_ERROR, _CRTDBG_MODE_FILE);
		_CrtSetReportFile(_CRT_ERROR, _CRTDBG_FILE_STDERR);
		_CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
		_CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
	}
};
inline report_to_stderr report_to_stderr_at_startup;
} // namespace hop_tests
#endif
