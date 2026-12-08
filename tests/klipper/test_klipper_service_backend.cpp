/**
 * @file test_klipper_service_backend.cpp
 * @brief Tests for machine/services/* backed by Docker containers.
 *
 * Unit tests inject RecordingServiceBackend so no docker/systemd is
 * touched.  DockerServiceBackend itself is exercised only when a docker
 * daemon and a local test image are available (GTEST_SKIP otherwise).
 */

#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <unistd.h>
#include <vector>

#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"
#include "tether/klipper/klippy/ServiceBackend.hpp"
#include "test_helpers.hpp"

using namespace tether::klipper::klippy;

namespace {

int runCmd(const std::string& cmd) {
    return std::system((cmd + " >/dev/null 2>&1").c_str());
}

std::string cmdOutput(const std::string& cmd) {
    FILE* fp = popen((cmd + " 2>/dev/null").c_str(), "r");
    if (!fp) return {};
    char buf[256];
    std::string out;
    while (fgets(buf, sizeof(buf), fp)) out += buf;
    pclose(fp);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r' ||
                           out.back() == ' '))
        out.pop_back();
    return out;
}

bool dockerAvailable() { return runCmd("docker info") == 0; }

bool dockerImageExists(const std::string& image) {
    return runCmd("docker image inspect " + image) == 0;
}

JsonValue params(std::map<std::string, JsonValue> m) {
    return JsonValue(std::move(m));
}
JsonValue str(const char* s) { return JsonValue(std::string(s)); }

/**@brief Look up services/<name> in a services/list response. */
const JsonValue* serviceEntry(const JsonValue& list, const char* name) {
    const JsonValue* result = list.find("result");
    if (result == nullptr) return nullptr;
    const auto* services = result->tryObject();
    if (services == nullptr) return nullptr;
    const auto it = services->find(name);
    return it == services->end() ? nullptr : &it->second;
}

std::string field(const JsonValue* obj, const char* key) {
    if (obj == nullptr) return {};
    const JsonValue* v = obj->find(key);
    return v != nullptr ? v->asString() : std::string();
}

class ServiceBackendTest : public ::testing::Test {
protected:
    void SetUp() override {
        server_ = std::make_unique<KlippyServer>();
        backend_ = std::make_shared<tether::klipper::test::RecordingServiceBackend>();
        backend_->next = {true, "", "active", "running"};
        server_->setServiceBackend(backend_);
    }

    JsonValue callService(const std::string& action,
                          const std::string& service) {
        return server_->callEndpoint(
            "machine/services/" + action,
            params({{"service", str(service.c_str())}}));
    }

    std::unique_ptr<KlippyServer> server_;
    std::shared_ptr<tether::klipper::test::RecordingServiceBackend> backend_;
};

TEST_F(ServiceBackendTest, RestartDelegatesToBackend) {
    auto r = callService("restart", "klipper");
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("result"));
    ASSERT_EQ(backend_->calls.size(), 1u);
    EXPECT_EQ(backend_->calls[0].serviceName, "klipper");
    EXPECT_EQ(backend_->calls[0].action, "restart");
}

TEST_F(ServiceBackendTest, BackendStateReflectedInServiceList) {
    backend_->next = {true, "", "inactive", "exited"};
    ASSERT_TRUE(callService("stop", "klipper").has("result"));

    auto list = server_->callEndpoint("machine/services/list", params({}));
    const JsonValue* klipper = serviceEntry(list, "klipper");
    ASSERT_NE(klipper, nullptr);
    EXPECT_EQ(field(klipper, "active_state"), "inactive");
    EXPECT_EQ(field(klipper, "sub_state"), "exited");
}

TEST_F(ServiceBackendTest, BackendErrorPropagates) {
    backend_->next = {false, "docker run failed", "inactive", "dead"};
    auto r = callService("restart", "klipper");
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("error"));
    EXPECT_EQ(r.find("error")->asString(), "docker run failed");
}

TEST_F(ServiceBackendTest, UnregisteredServiceNeverReachesBackend) {
    auto r = callService("restart", "nosuchsvc");
    EXPECT_TRUE(r.has("error"));
    EXPECT_TRUE(backend_->calls.empty());
}

TEST_F(ServiceBackendTest, ServiceSpecReachesBackend) {
    server_->configureServiceContainer(
        "klipper", "my-klipper", "klipper:latest",
        {"klippy", "-i", "printer.cfg"});
    ASSERT_TRUE(callService("start", "klipper").has("result"));
    ASSERT_EQ(backend_->calls.size(), 1u);
    EXPECT_EQ(backend_->calls[0].spec.container, "my-klipper");
    EXPECT_EQ(backend_->calls[0].spec.image, "klipper:latest");
    EXPECT_EQ(backend_->calls[0].spec.runArgs.size(), 3u);
}

TEST_F(ServiceBackendTest, EmptyServiceNameRejected) {
    auto r = server_->callEndpoint(
        "machine/services/restart", params({{"service", str("")}}));
    EXPECT_TRUE(r.has("error"));
    EXPECT_TRUE(backend_->calls.empty());
}

// ---------------------------------------------------------------------------
// Real DockerServiceBackend — only when docker + a local image exist.
// ---------------------------------------------------------------------------

class DockerServiceBackendTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        if (!dockerAvailable())
            GTEST_SKIP() << "docker daemon not available";
        if (!dockerImageExists("alpine"))
            GTEST_SKIP() << "alpine image not present locally";
    }

    void SetUp() override {
        container_ = "tether-svctest-" + std::to_string(::getpid());
        server_ = std::make_unique<KlippyServer>();
        server_->configureServiceContainer(
            "klipper", container_, "alpine", {"sleep", "infinity"});
        // Always clean up any leftover container from a previous run.
        runCmd("docker rm -f " + container_);
    }

    void TearDown() override {
        runCmd("docker rm -f " + container_);
    }

    JsonValue callService(const std::string& action) {
        return server_->callEndpoint(
            "machine/services/" + action,
            params({{"service", str("klipper")}}));
    }

    bool containerRunning() const {
        return cmdOutput("docker inspect -f '{{.State.Status}}' " + container_) ==
               "running";
    }

    std::string container_;
    std::unique_ptr<KlippyServer> server_;
};

TEST_F(DockerServiceBackendTest, RestartCreatesAndStopsContainer) {
    // restart = full recreate: container must not exist beforehand.
    auto r = callService("restart");
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("result"))
        << (r.has("error") ? r.find("error")->asString() : "");
    EXPECT_TRUE(containerRunning());

    // State is reflected in services/list.
    auto list = server_->callEndpoint("machine/services/list", params({}));
    const JsonValue* klipper = serviceEntry(list, "klipper");
    ASSERT_NE(klipper, nullptr);
    EXPECT_EQ(field(klipper, "active_state"), "active");

    // stop -> container exits, state goes inactive.
    r = callService("stop");
    EXPECT_TRUE(r.has("result"));
    EXPECT_FALSE(containerRunning());
    list = server_->callEndpoint("machine/services/list", params({}));
    klipper = serviceEntry(list, "klipper");
    ASSERT_NE(klipper, nullptr);
    EXPECT_EQ(field(klipper, "active_state"), "inactive");

    // restart again recreates from scratch.
    r = callService("restart");
    EXPECT_TRUE(r.has("result"));
    EXPECT_TRUE(containerRunning());
}

TEST_F(DockerServiceBackendTest, StartSelfSetupsMissingContainer) {
    // No container exists yet — start must create it (docker run).
    auto r = callService("start");
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("result"))
        << (r.has("error") ? r.find("error")->asString() : "");
    EXPECT_TRUE(containerRunning());
}

TEST_F(DockerServiceBackendTest, StopMissingContainerIsIdempotent) {
    // No container exists — stop succeeds and reports inactive.
    auto r = callService("stop");
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("result"))
        << (r.has("error") ? r.find("error")->asString() : "");
    auto list = server_->callEndpoint("machine/services/list", params({}));
    const JsonValue* klipper = serviceEntry(list, "klipper");
    ASSERT_NE(klipper, nullptr);
    EXPECT_EQ(field(klipper, "active_state"), "inactive");
}

TEST_F(DockerServiceBackendTest, RestartWithoutImageFails) {
    // A service with no configured image must fail cleanly rather than
    // touching the host or pulling an arbitrary image.
    server_->registerService("imgless", "inactive", "dead");
    auto r = server_->callEndpoint(
        "machine/services/restart",
        params({{"service", str("imgless")}}));
    ASSERT_TRUE(r.isObject());
    EXPECT_TRUE(r.has("error"));
}

TEST(DockerServiceBackendUnit, RejectsInvalidContainerName) {
    DockerServiceBackend backend;
    ServiceSpec spec;
    spec.container = "bad;name$(rm -rf /)";
    auto res = backend.apply(spec, "klipper", "restart");
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.error.empty());
}

TEST(DockerServiceBackendUnit, MissingImageFails) {
    DockerServiceBackend backend;
    ServiceSpec spec; // no image; TETHER_SERVICE_IMAGE assumed unset
    auto res = backend.apply(spec, "definitely-not-a-real-service-xyz",
                             "restart");
    EXPECT_FALSE(res.ok);
}

} // namespace
