#include "pch.h"
#include "particle_shaders.h"
#include "stereo_view.h"
#include "cemu/cemu_host.h"
#include "cemu/guest_memory.h"
#include "utils/platform.h"
#include <zstd.h>

namespace ParticleShaders {

static constexpr uint32_t VertexShaderHeaderSize = 0x134;
static constexpr uint32_t ProgramOffset = 0x200;
static constexpr uint32_t ProgramSizeOffset = 0xD0;
static constexpr uint32_t ProgramPointerOffset = 0xD4;
static constexpr uint32_t MaxProgramSize = 0x10000;
static constexpr uint32_t CopyWord = 0xFFFF0000;

static std::mutex s_mutex;
static std::atomic<uint64_t> s_unknownHashes = 0;
static std::atomic<uint64_t> s_skippedInputs = 0;
static std::atomic<uint64_t> s_replacements = 0;

struct Blob {
    uint64_t hash;
    uint64_t patchedHash;
    uint32_t guestOffset;
    uint32_t dataOffset;
    uint32_t size;
    uint32_t originalSize;
    std::array<uint32_t, 0xD0 / 4> registers;
    uint32_t outputCount;
    std::array<uint8_t, 40> outputs;
};
static_assert(sizeof(Blob) == 288);

struct ResourceHeader {
    std::array<char, 4> magic;
    uint32_t version;
    uint32_t count;
    uint32_t guestArenaSize;
    uint32_t entrySize;
    uint32_t unpackedSize;
};

static bool s_resourceLoaded = false;
static std::vector<Blob> s_blobs;
static std::vector<uint32_t> s_patchWords;
static uint32_t s_guestArenaSize = 0;

static void LoadEmbeddedPatches() {
    s_resourceLoaded = true;
    const std::span<const uint8_t> resource = Platform::GetParticleShaderResource();
    ResourceHeader header = {};
    if (resource.size() < sizeof(header)) {
        Log::print<WARNING>("BotW EFT shader resource is missing");
        return;
    }
    memcpy(&header, resource.data(), sizeof(header));
    const uint64_t entriesSize = (uint64_t)header.count * sizeof(Blob);
    if (memcmp(header.magic.data(), "BVPS", 4) != 0 || header.version != 2 || header.entrySize != sizeof(Blob) ||
        !header.count || entriesSize >= header.unpackedSize || header.unpackedSize > 32 * 1024 * 1024 || (header.unpackedSize & 3)) {
        Log::print<WARNING>("BotW EFT shader resource is invalid");
        return;
    }

    // Only the index and deltas are unpacked here. Programs are built as EFT registers them.
    const auto compressed = resource.subspan(sizeof(header));
    std::vector<uint32_t> words(header.unpackedSize / sizeof(uint32_t));
    if (ZSTD_decompress(words.data(), header.unpackedSize, compressed.data(), compressed.size()) != header.unpackedSize) {
        Log::print<WARNING>("Could not unpack BotW EFT shader patches");
        return;
    }
    std::vector<Blob> blobs(header.count);
    memcpy(blobs.data(), words.data(), entriesSize);
    uint64_t lastHash = 0;
    uint64_t guestEnd = 0;
    for (const Blob& blob : blobs) {
        const uint64_t slotEnd = (uint64_t)blob.guestOffset + ProgramOffset + blob.size;
        const bool validSlot = blob.guestOffset >= guestEnd && slotEnd <= header.guestArenaSize;
        const bool validPatch = blob.dataOffset >= entriesSize && (uint64_t)blob.dataOffset + blob.size <= header.unpackedSize;
        const bool validSizes = blob.size && blob.size <= MaxProgramSize && blob.originalSize && blob.originalSize <= MaxProgramSize;
        const bool aligned = ((blob.size | blob.originalSize | blob.dataOffset) & 3) == 0;
        if (blob.hash <= lastHash || !validSlot || !validPatch || !validSizes || !aligned || blob.outputCount > blob.outputs.size()) {
            Log::print<WARNING>("Invalid BotW EFT shader patch");
            return;
        }
        lastHash = blob.hash;
        guestEnd = slotEnd;
    }
    s_blobs = std::move(blobs);
    s_patchWords = std::move(words);
    s_guestArenaSize = header.guestArenaSize;
}

static uint64_t HashProgram(const uint8_t* data, size_t size) {
    uint64_t hash = 0xcbf29ce484222325;
    for (size_t index = 0; index < size; index++) {
        hash ^= data[index];
        hash *= 0x100000001b3;
    }
    return hash;
}

static bool ApplyPatch(const Blob& blob, const uint8_t* original, uint8_t* destination) {
    // EFT can register the same shader more than once. The guest arena can also be remapped.
    if (HashProgram(destination, blob.size) == blob.patchedHash) {
        return true;
    }

    // Keep an existing guest slot intact until the whole patch has been verified.
    // The registration mutex protects this scratch buffer.
    static std::array<uint32_t, MaxProgramSize / 4> program;
    const uint32_t* patch = s_patchWords.data() + blob.dataOffset / 4;
    for (uint32_t index = 0; index < blob.size / 4; index++) {
        const uint32_t word = patch[index];
        if (word < CopyWord) {
            program[index] = word;
            continue;
        }
        // The compiler can move an instruction or just reuse one half of it.
        const uint32_t source = word - CopyWord;
        if (source >= blob.originalSize / 4) {
            return false;
        }
        memcpy(&program[index], original + source * 4, sizeof(uint32_t));
    }
    if (HashProgram(reinterpret_cast<const uint8_t*>(program.data()), blob.size) != blob.patchedHash) {
        return false;
    }
    memcpy(destination, program.data(), blob.size);
    return true;
}

static bool IsPairedPixelShaderCompatible(const Blob& blob, uint32_t pixelShader) {
    if (!pixelShader) {
        return false;
    }
    const uint32_t inputControl0 = Guest::Get<uint32_t>(pixelShader + 0x08).getLE();
    const uint32_t inputCount = Guest::Get<uint32_t>(pixelShader + 0x0C).getLE();
    if (inputCount > 32) {
        return false;
    }
    const bool positionEnabled = ((inputControl0 >> 8) & 1) != 0;
    const uint32_t positionIndex = positionEnabled ? (inputControl0 >> 10) & 0x1F : 0xFFFFFFFF;
    for (uint32_t index = 0; index < inputCount; index++) {
        if (index == positionIndex) {
            continue;
        }
        const uint32_t semantic = Guest::Get<uint32_t>(pixelShader + 0x10 + index * 4).getLE() & 0xFF;
        if (semantic == 0xFF ||
            std::find(blob.outputs.begin(), blob.outputs.begin() + blob.outputCount, semantic) ==
                (blob.outputs.begin() + blob.outputCount)) {
            return false;
        }
    }
    return true;
}

static const Blob* FindBlob(uint64_t hash) {
    const auto found = std::ranges::lower_bound(s_blobs, hash, {}, &Blob::hash);
    return found != s_blobs.end() && found->hash == hash ? &*found : nullptr;
}

static void WriteBe32(uint8_t* destination, uint32_t value) {
    const uint32_t swapped = swapEndianness(value);
    memcpy(destination, &swapped, sizeof(swapped));
}

static void hook_ReplaceParticleShader(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    const uint32_t record = hCPU->gpr[3];
    const uint32_t originalShader = Guest::Get<uint32_t>(record).getLE();
    if (!originalShader) {
        s_skippedInputs++;
        return;
    }
    const uint32_t programSize = Guest::Get<uint32_t>(originalShader + ProgramSizeOffset).getLE();
    const uint32_t programAddress = Guest::Get<uint32_t>(originalShader + ProgramPointerOffset).getLE();
    if (!programAddress || !programSize || (programSize & 3) || programSize > MaxProgramSize) {
        s_skippedInputs++;
        return;
    }

    const uint8_t* original = Guest::HostPointer<const uint8_t>(programAddress);
    const uint64_t hash = HashProgram(original, programSize);
    // Enemy_Appear_Soil and Stalnox's Giant_GroundEscape share this debris mesh shader.
    // Its VR replacement stretches triangles across the view. Snow and sand use a separate program.
    constexpr uint64_t GroundDebrisVertexShader = 0xD23314256535195CULL;
    if (hash == GroundDebrisVertexShader) {
        s_skippedInputs++;
        return;
    }

    const std::scoped_lock lock(s_mutex);
    if (!s_resourceLoaded) {
        LoadEmbeddedPatches();
    }
    const Blob* blob = FindBlob(hash);
    if (!blob) {
        s_unknownHashes++;
        return;
    }
    const uint32_t originalPixelShader = Guest::Get<uint32_t>(record + 4).getLE();
    if (programSize != blob->originalSize || !IsPairedPixelShaderCompatible(*blob, originalPixelShader)) {
        s_skippedInputs++;
        return;
    }

    const CemuHost::GuestMemoryArea arena = CemuHost::GetGuestMemoryArea();
    if (!arena.host || !arena.guest || s_guestArenaSize > arena.size) {
        s_skippedInputs++;
        return;
    }
    uint8_t* guestHeader = arena.host + blob->guestOffset;
    if (!ApplyPatch(*blob, original, guestHeader + ProgramOffset)) {
        s_skippedInputs++;
        return;
    }
    Guest::Read(originalShader, reinterpret_cast<std::array<uint8_t, VertexShaderHeaderSize>*>(guestHeader));
    for (size_t index = 0; index < blob->registers.size(); index++) {
        WriteBe32(guestHeader + index * sizeof(uint32_t), blob->registers[index]);
    }
    WriteBe32(guestHeader + ProgramSizeOffset, blob->size);
    WriteBe32(guestHeader + ProgramPointerOffset, arena.guest + blob->guestOffset + ProgramOffset);

    Guest::Set<uint32_t>(record, arena.guest + blob->guestOffset);
    s_replacements++;
}

// EFT builds this block once, before the two eye projections are replayed.
// Both eyes need the same world-space pivot target, including room-scale motion.
static void hook_SetParticleEyeCentre(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;

    const uint32_t handle = hCPU->gpr[3];
    if (!handle || Guest::Get<uint32_t>(handle + 4).getLE() != 0x140) {
        return;
    }
    const uint32_t block = Guest::Get<uint32_t>(handle).getLE();
    if (!block) {
        return;
    }

    // Match hook_captureParticleBuf's perspective check. Leave light views alone.
    const auto projectionW = Guest::Get<BEVec3>(block + 0x70).getLE();
    if (projectionW != glm::fvec3(0.0f, 0.0f, -1.0f) || Guest::Get<float>(block + 0x7C).getLE() != 0.0f) {
        return;
    }
    if (const auto centre = StereoView::GetEyeCentre()) {
        Guest::Set(block + 0x110, BEVec3(centre->x, centre->y, centre->z));
    }
}

void RegisterHooks() {
    CemuHost::RegisterHook("hook_SetParticleEyeCentre", &hook_SetParticleEyeCentre);
    CemuHost::RegisterHook("hook_ReplaceParticleShader", &hook_ReplaceParticleShader);
}

void LogStatus() {
    Log::print<INFO>(
        "BotW EFT shader replacements: {}, unknown hashes: {}, skipped inputs: {}",
        s_replacements.load(),
        s_unknownHashes.load(),
        s_skippedInputs.load()
    );
}

}
