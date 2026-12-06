#include "pch.h"

#include "logger.h"
#include "bettervr_version.h"
#include "cemu/cemu_host.h"

#if !defined(_WIN32)
#include <fstream>
#include <unistd.h>
#endif

static void OpenConsole();
static void CloseConsole();
static void WriteToConsole(const char* data, size_t size);
static void WriteToDebugger(const char* text);
static uint32_t CurrentThreadId();
static uint32_t CurrentProcessId();
static void LogSystemHardwareInfo();

#if defined(_WIN32)

static HANDLE s_consoleHandle = NULL;

static void OpenConsole() {
    AllocConsole();
    SetConsoleTitleA("BetterVR Debugging Console");
    s_consoleHandle = GetStdHandle(STD_OUTPUT_HANDLE);
}

static void CloseConsole() {
    s_consoleHandle = NULL;
    FreeConsole();
}

static void WriteToConsole(const char* data, size_t size) {
    if (s_consoleHandle == NULL || s_consoleHandle == INVALID_HANDLE_VALUE) {
        return;
    }
    DWORD charsWritten = 0;
    WriteConsoleA(s_consoleHandle, data, (DWORD)size, &charsWritten, NULL);
}

static void WriteToDebugger(const char* text) {
    OutputDebugStringA(text);
}

static uint32_t CurrentThreadId() {
    return GetCurrentThreadId();
}

static uint32_t CurrentProcessId() {
    return GetCurrentProcessId();
}

static void LogSystemHardwareInfo() {
    int cpuInfo[4] = {0, 0, 0, 0};
    __cpuid(cpuInfo, 0x80000000);
    const unsigned int maxExId = static_cast<unsigned int>(cpuInfo[0]);

    std::string cpuBrand;
    if (maxExId >= 0x80000004) {
        char brand[49] = {};
        __cpuid(reinterpret_cast<int*>(brand + 0), 0x80000002);
        __cpuid(reinterpret_cast<int*>(brand + 16), 0x80000003);
        __cpuid(reinterpret_cast<int*>(brand + 32), 0x80000004);
        cpuBrand = brand;
        while (!cpuBrand.empty() && cpuBrand.front() == ' ') cpuBrand.erase(cpuBrand.begin());
        while (!cpuBrand.empty() && cpuBrand.back() == ' ') cpuBrand.pop_back();
        if (!cpuBrand.empty()) {
            Log::print<INFO>("CPU: {}", cpuBrand.c_str());
        }
    }

    MEMORYSTATUSEX statex{};
    statex.dwLength = sizeof(statex);
    if (GlobalMemoryStatusEx(&statex)) {
        const double totalGiB = double(statex.ullTotalPhys) / (1024.0 * 1024.0 * 1024.0);
        Log::print<INFO>("RAM: {:.2f} GiB", totalGiB);
    }
}

#else

static int s_consoleDescriptor = -1;

static void OpenConsole() {
    s_consoleDescriptor = STDERR_FILENO;
}

static void CloseConsole() {
    s_consoleDescriptor = -1;
}

static void WriteToConsole(const char* data, size_t size) {
    if (s_consoleDescriptor < 0) {
        return;
    }
    while (size > 0) {
        const ssize_t written = write(s_consoleDescriptor, data, size);
        if (written <= 0) {
            break;
        }
        data += written;
        size -= (size_t)written;
    }
}

static void WriteToDebugger(const char*) {
}

static uint32_t CurrentThreadId() {
    return (uint32_t)gettid();
}

static uint32_t CurrentProcessId() {
    return (uint32_t)getpid();
}

static void LogSystemHardwareInfo() {
    std::ifstream cpuInfo("/proc/cpuinfo");
    for (std::string line; std::getline(cpuInfo, line);) {
        if (!line.starts_with("model name")) {
            continue;
        }
        const size_t separator = line.find(':');
        if (separator == std::string::npos) {
            continue;
        }
        std::string cpuBrand = line.substr(separator + 1);
        while (!cpuBrand.empty() && cpuBrand.front() == ' ') cpuBrand.erase(cpuBrand.begin());
        while (!cpuBrand.empty() && cpuBrand.back() == ' ') cpuBrand.pop_back();
        if (!cpuBrand.empty()) {
            Log::print<INFO>("CPU: {}", cpuBrand.c_str());
        }
        break;
    }

    const long pageCount = sysconf(_SC_PHYS_PAGES);
    const long pageSize = sysconf(_SC_PAGE_SIZE);
    if (pageCount > 0 && pageSize > 0) {
        Log::print<INFO>("RAM: {:.2f} GiB", double(pageCount) * double(pageSize) / (1024.0 * 1024.0 * 1024.0));
    }
}

#endif

static std::mutex s_consoleMutex;
static constinit std::atomic_bool s_consoleOpen = false;
static constinit std::atomic_bool s_showTimestamps = true;
static constinit std::atomic_bool s_showThreadIds = false;
static const uint32_t s_processId = CurrentProcessId();
static thread_local std::string s_line;

static const char* GetLogTypeName(LogType type) {
    switch (type) {
        case RENDERING: return "RENDER";
        case INTEROP: return "INTEROP";
        case CONTROLS: return "CONTROL";
        case PPC: return "PPC";
        case XR_DEBUGUTILS: return "XR";
        case ARROW_SHOT_CAPTURE: return "ARROW";
        case ROOMSCALE: return "ROOMSCALE";
        case INFO: return "INFO";
        case WARNING: return "WARN";
        case ERROR: return "ERROR";
        case VERBOSE: return "VERBOSE";
    }
    return "?";
}

void Log::submit(LogType type, std::string_view message) {
    s_line.clear();
    if (s_showThreadIds.load(std::memory_order_relaxed)) {
        fmt::format_to(std::back_inserter(s_line), "[{}:{}] ", s_processId, CurrentThreadId());
    }
    fmt::format_to(std::back_inserter(s_line), "[{:<7}] ", GetLogTypeName(type));
    s_line.append(message);

    CemuHost::WriteLog(s_line, s_showTimestamps.load(std::memory_order_relaxed));

    s_line.append("\n");
    if (s_consoleOpen.load(std::memory_order_relaxed)) {
        std::scoped_lock lock(s_consoleMutex);
        WriteToConsole(s_line.data(), s_line.size());
    }
#ifdef _DEBUG
    WriteToDebugger(s_line.c_str());
#endif
}

Log::Log() {
    Log::print<INFO>("Successfully started BetterVR {}!", BETTERVR_VERSION_STRING);
    LogSystemHardwareInfo();
}

void Log::SetShowTimestamps(bool enabled) {
    s_showTimestamps.store(enabled, std::memory_order_relaxed);
}

void Log::SetShowThreadIds(bool enabled) {
    s_showThreadIds.store(enabled, std::memory_order_relaxed);
}

void Log::SetConsoleVisible(bool visible) {
    std::scoped_lock lock(s_consoleMutex);
    if (s_consoleOpen.load(std::memory_order_relaxed) == visible) {
        return;
    }
    s_consoleOpen.store(visible, std::memory_order_relaxed);
    if (visible) {
        OpenConsole();
    }
    else {
        CloseConsole();
    }
}

void Log::Flush() {
    CemuHost::FlushLog();
}

void Log::printTimeElapsed(const char* message_prefix, uint64_t startTimeStamp) {
    Log::print<INFO>("{}: {} ms", message_prefix, (double)(GetTimeStamp() - startTimeStamp) / 1000000.0);
}
