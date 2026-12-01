// tests/support/catch_main.cpp - Catch2 entry point for every g2m test
// executable (instead of Catch2::Catch2WithMain): installs the headless CRT
// handlers first so a failing assert cannot hang a CI run on a dialog, and
// removes the process's temp root (test_tmp.h) when the run ends.

#include "headless_env.h"
#include "test_tmp.h"

#include <catch2/catch_session.hpp>
#include <catch2/catch_test_case_info.hpp>
#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

namespace {
class TempRootListener : public Catch::EventListenerBase {
public:
    using Catch::EventListenerBase::EventListenerBase;
    void testRunEnded(const Catch::TestRunStats&) override { g2m_test::cleanup_temp_root(); }
};
CATCH_REGISTER_LISTENER(TempRootListener)
} // namespace

int main(int argc, char* argv[]) {
    g2m_test::install_headless_crt_handlers();
    return Catch::Session().run(argc, argv);
}
