#include "pch.h"

#include "guide_images.h"

#include "cemu/cemu_host.h"
#include "cemu/guest_memory.h"

#include <future>

#include "guide_whistle_picture.h"
#include "stb_image.h"

namespace GuideImages {
static constexpr uint8_t kLayoutFormatBC4Alpha = 16;
static constexpr uint8_t kLayoutFormatBC5LumAlpha = 17;
static constexpr uint32_t kTextureFormatRGBA8 = 0x1A;
static constexpr uint32_t kTextureFormatRGBA8Srgb = 0x41A;

static uint16_t ReadU16(std::span<const uint8_t> data, size_t offset) {
    if (offset + 2 > data.size())
        return 0;
    return (uint16_t)((data[offset] << 8) | data[offset + 1]);
}

static uint32_t ReadU32(std::span<const uint8_t> data, size_t offset) {
    if (offset + 4 > data.size())
        return 0;
    return ((uint32_t)data[offset] << 24) | ((uint32_t)data[offset + 1] << 16) | ((uint32_t)data[offset + 2] << 8) | data[offset + 3];
}

static bool HasMagic(std::span<const uint8_t> data, size_t offset, const char* magic) {
    return offset + 4 <= data.size() && memcmp(data.data() + offset, magic, 4) == 0;
}

static std::vector<uint8_t> DecompressYaz0(std::span<const uint8_t> data) {
    if (!HasMagic(data, 0, "Yaz0") || data.size() < 16)
        return {};
    std::vector<uint8_t> out(ReadU32(data, 4));
    size_t src = 16;
    size_t dst = 0;
    uint8_t header = 0;
    int headerBits = 0;
    while (dst < out.size() && src < data.size()) {
        if (headerBits == 0) {
            header = data[src++];
            headerBits = 8;
        }
        if ((header & 0x80) != 0) {
            if (src >= data.size())
                break;
            out[dst++] = data[src++];
        }
        else {
            if (src + 2 > data.size())
                break;
            const uint8_t first = data[src++];
            const uint8_t second = data[src++];
            const size_t distance = (((size_t)(first & 0x0F) << 8) | second) + 1;
            size_t length = first >> 4;
            if (length == 0) {
                if (src >= data.size())
                    break;
                length = (size_t)data[src++] + 0x12;
            }
            else {
                length += 2;
            }
            if (distance > dst)
                break;
            for (size_t i = 0; i < length && dst < out.size(); i++, dst++)
                out[dst] = out[dst - distance];
        }
        header <<= 1;
        headerBits--;
    }
    if (dst != out.size())
        return {};
    return out;
}

static std::span<const uint8_t> FindSarcFile(std::span<const uint8_t> sarc, std::string_view name) {
    if (!HasMagic(sarc, 0, "SARC") || ReadU16(sarc, 6) != 0xFEFF)
        return {};
    const size_t dataStart = ReadU32(sarc, 0x0C);
    const size_t sfat = ReadU16(sarc, 4);
    if (!HasMagic(sarc, sfat, "SFAT"))
        return {};
    const uint16_t nodeCount = ReadU16(sarc, sfat + 6);
    const size_t nodes = sfat + ReadU16(sarc, sfat + 4);
    const size_t sfnt = nodes + (size_t)nodeCount * 16;
    if (!HasMagic(sarc, sfnt, "SFNT"))
        return {};
    const size_t names = sfnt + ReadU16(sarc, sfnt + 4);

    for (size_t i = 0; i < nodeCount; i++) {
        const size_t node = nodes + i * 16;
        const uint32_t attributes = ReadU32(sarc, node + 4);
        if ((attributes & 0x01000000) == 0)
            continue;
        const size_t nameStart = names + (size_t)(attributes & 0xFFFF) * 4;
        if (nameStart + name.size() >= sarc.size() || memcmp(sarc.data() + nameStart, name.data(), name.size()) != 0 || sarc[nameStart + name.size()] != 0)
            continue;
        const size_t start = dataStart + ReadU32(sarc, node + 8);
        const size_t end = dataStart + ReadU32(sarc, node + 12);
        if (start > end || end > sarc.size())
            return {};
        return sarc.subspan(start, end - start);
    }
    return {};
}

static uint32_t PixelIndexInMicroTile(uint32_t x, uint32_t y, uint32_t bitsPerElement) {
    std::array<uint32_t, 6> bits;
    switch (bitsPerElement) {
        case 8: bits = { x & 1, (x >> 1) & 1, (x >> 2) & 1, (y >> 1) & 1, y & 1, (y >> 2) & 1 }; break;
        case 16: bits = { x & 1, (x >> 1) & 1, (x >> 2) & 1, y & 1, (y >> 1) & 1, (y >> 2) & 1 }; break;
        case 64: bits = { x & 1, y & 1, (x >> 1) & 1, (x >> 2) & 1, (y >> 1) & 1, (y >> 2) & 1 }; break;
        case 128: bits = { y & 1, x & 1, (x >> 1) & 1, (x >> 2) & 1, (y >> 1) & 1, (y >> 2) & 1 }; break;
        default: bits = { x & 1, (x >> 1) & 1, y & 1, (x >> 2) & 1, (y >> 1) & 1, (y >> 2) & 1 }; break;
    }
    uint32_t index = 0;
    for (size_t i = 0; i < bits.size(); i++)
        index |= bits[i] << i;
    return index;
}

// the GX2 1D and 2D thin tilings, 2 pipes, 4 banks and a 256 byte pipe interleave
static std::optional<size_t> TiledOffset(uint32_t x, uint32_t y, uint32_t bitsPerElement, uint32_t pitch, uint32_t tileMode, uint32_t pipeBankSwizzle) {
    const uint32_t elementOffset = (bitsPerElement * PixelIndexInMicroTile(x, y, bitsPerElement)) / 8;
    if (tileMode == 1)
        return ((size_t)x + (size_t)pitch * y) * bitsPerElement / 8;
    if (tileMode == 2)
        return (size_t)bitsPerElement * 8 * ((x >> 3) + (pitch >> 3) * (y >> 3)) + elementOffset;
    if (tileMode != 4)
        return std::nullopt;

    uint32_t bank = (y >> 4) & 3;
    bank = ((bank >> 1) | (bank << 1)) ^ (x >> 3);
    uint32_t bankPipe = ((((y >> 3) ^ (x >> 3)) & 1) + 2 * (bank & 3)) ^ pipeBankSwizzle;
    bankPipe %= 8;
    const uint32_t pipe = bankPipe % 2;
    bank = bankPipe / 2;

    constexpr uint32_t MacroTilePitch = 32;
    constexpr uint32_t MacroTileHeight = 16;
    const size_t macroTileBytes = (size_t)bitsPerElement * MacroTilePitch * MacroTileHeight / 8;
    const size_t macroTileOffset = ((x / MacroTilePitch) + (size_t)(pitch / MacroTilePitch) * (y / MacroTileHeight)) * macroTileBytes;
    const size_t macroSliceOffset = (macroTileOffset >> 3) + elementOffset;
    return ((macroSliceOffset & ~(size_t)0xFF) << 3) | (macroSliceOffset & 0xFF) | ((size_t)pipe << 8) | ((size_t)bank << 9);
}

static std::array<uint8_t, 16> DecodeBC4Block(const uint8_t* block) {
    const uint32_t first = block[0];
    const uint32_t second = block[1];
    std::array<uint8_t, 8> palette = { (uint8_t)first, (uint8_t)second };
    if (first > second) {
        for (uint32_t i = 1; i < 7; i++)
            palette[i + 1] = (uint8_t)(((7 - i) * first + i * second) / 7);
    }
    else {
        for (uint32_t i = 1; i < 5; i++)
            palette[i + 1] = (uint8_t)(((5 - i) * first + i * second) / 5);
        palette[6] = 0;
        palette[7] = 255;
    }
    uint64_t indices = 0;
    for (int i = 0; i < 6; i++)
        indices |= (uint64_t)block[2 + i] << (8 * i);
    std::array<uint8_t, 16> values;
    for (int i = 0; i < 16; i++)
        values[i] = palette[(indices >> (3 * i)) & 7];
    return values;
}

static Game::GuideImage Untile(std::span<const uint8_t> data, uint32_t width, uint32_t height, uint32_t pitch, uint32_t tileMode, uint32_t pipeBankSwizzle, uint32_t bitsPerElement, bool blockCompressed, auto&& writeElement) {
    const uint32_t elementsWide = blockCompressed ? (width + 3) / 4 : width;
    const uint32_t elementsHigh = blockCompressed ? (height + 3) / 4 : height;
    Game::GuideImage image = { width, height, std::vector<uint8_t>((size_t)width * height * 4), false };
    for (uint32_t y = 0; y < elementsHigh; y++) {
        for (uint32_t x = 0; x < elementsWide; x++) {
            const std::optional<size_t> offset = TiledOffset(x, y, bitsPerElement, pitch, tileMode, pipeBankSwizzle);
            if (!offset.has_value() || offset.value() + bitsPerElement / 8 > data.size())
                return {};
            writeElement(image, x, y, data.data() + offset.value());
        }
    }
    return image;
}

static void StorePremultiplied(Game::GuideImage& image, uint32_t x, uint32_t y, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    if (x >= image.width || y >= image.height)
        return;
    uint8_t* pixel = &image.pixels[((size_t)y * image.width + x) * 4];
    pixel[0] = (uint8_t)((r * a + 127) / 255);
    pixel[1] = (uint8_t)((g * a + 127) / 255);
    pixel[2] = (uint8_t)((b * a + 127) / 255);
    pixel[3] = a;
}

static Game::GuideImage DecodeLayoutImage(std::span<const uint8_t> file) {
    if (file.size() < 0x28)
        return {};
    const size_t footer = file.size() - 0x28;
    if (!HasMagic(file, footer, "FLIM") || ReadU16(file, footer + 4) != 0xFEFF || !HasMagic(file, footer + 0x14, "imag"))
        return {};
    const uint32_t width = ReadU16(file, footer + 0x1C);
    const uint32_t height = ReadU16(file, footer + 0x1E);
    const uint8_t format = file[footer + 0x22];
    const uint8_t swizzleTileMode = file[footer + 0x23];
    const uint32_t imageSize = ReadU32(file, footer + 0x24);
    if (imageSize > footer || (format != kLayoutFormatBC4Alpha && format != kLayoutFormatBC5LumAlpha))
        return {};

    const uint32_t bitsPerElement = format == kLayoutFormatBC4Alpha ? 64 : 128;
    const uint32_t blocksWide = (width + 3) / 4;
    const uint32_t blocksHigh = (height + 3) / 4;
    uint32_t tileMode = swizzleTileMode & 0x1F;
    uint32_t pitch = (blocksWide + 31) & ~31u;
    if (tileMode != 4 || (size_t)pitch * ((blocksHigh + 15) & ~15u) * bitsPerElement / 8 > imageSize) {
        tileMode = 2;
        pitch = (blocksWide + 7) & ~7u;
    }

    Game::GuideImage image = Untile(file.first(imageSize), width, height, pitch, tileMode, (swizzleTileMode >> 5) & 7, bitsPerElement, true, [format](Game::GuideImage& target, uint32_t x, uint32_t y, const uint8_t* block) {
        const std::array<uint8_t, 16> first = DecodeBC4Block(block);
        const std::array<uint8_t, 16> alpha = format == kLayoutFormatBC4Alpha ? first : DecodeBC4Block(block + 8);
        for (uint32_t i = 0; i < 16; i++) {
            const uint8_t luminance = format == kLayoutFormatBC4Alpha ? 255 : first[i];
            StorePremultiplied(target, x * 4 + i % 4, y * 4 + i / 4, luminance, luminance, luminance, alpha[i]);
        }
    });
    image.tinted = true;
    return image;
}

static Game::GuideImage DecodeItemIcon(std::span<const uint8_t> resource) {
    constexpr std::string_view TextureMagic = "FTEX";
    const auto found = std::search(resource.begin(), resource.end(), TextureMagic.begin(), TextureMagic.end());
    if (found == resource.end())
        return {};
    const size_t texture = (size_t)(found - resource.begin());
    const uint32_t width = ReadU32(resource, texture + 0x08);
    const uint32_t height = ReadU32(resource, texture + 0x0C);
    const uint32_t format = ReadU32(resource, texture + 0x18);
    const uint32_t imageSize = ReadU32(resource, texture + 0x24);
    const uint32_t tileMode = ReadU32(resource, texture + 0x34);
    const uint32_t swizzle = ReadU32(resource, texture + 0x38);
    const uint32_t pitch = ReadU32(resource, texture + 0x40);
    const size_t dataStart = texture + 0xB0 + (int32_t)ReadU32(resource, texture + 0xB0);
    if ((format != kTextureFormatRGBA8 && format != kTextureFormatRGBA8Srgb) || width == 0 || height == 0 || width > 256 || height > 256 || dataStart + imageSize > resource.size())
        return {};

    return Untile(resource.subspan(dataStart, imageSize), width, height, pitch, tileMode, (swizzle >> 8) & 7, 32, false, [](Game::GuideImage& target, uint32_t x, uint32_t y, const uint8_t* pixel) {
        StorePremultiplied(target, x, y, pixel[0], pixel[1], pixel[2], pixel[3]);
    });
}

struct ReceivedFile {
    std::string name;
    std::vector<uint8_t> data;
};

static std::mutex s_receivedMutex;
static std::vector<ReceivedFile> s_received;
static std::future<std::vector<Game::GuideImage>> s_decoded;
static std::optional<std::vector<Game::GuideImage>> s_images;

// the pouch item type is 0 weapon, 1 bow, 2 arrow, 3 shield, rank 0 is the equipped one and the rest are others you carry
struct EquippedSlot {
    Id id;
    Id fallback;
    uint32_t pouchType;
    uint32_t rank;
};
static constexpr std::array s_equippedSlots = {
    EquippedSlot{ EquippedWeapon, Sword, 0, 0 },
    EquippedSlot{ EquippedBow, Bow, 1, 0 },
    EquippedSlot{ EquippedArrow, None, 2, 0 },
    EquippedSlot{ EquippedShield, None, 3, 0 },
    EquippedSlot{ StackedWeapon1, None, 0, 1 },
    EquippedSlot{ StackedWeapon2, None, 0, 2 },
    EquippedSlot{ StackedBow1, None, 1, 1 },
    EquippedSlot{ StackedBow2, None, 1, 2 },
    EquippedSlot{ StackedArrow1, None, 2, 1 },
    EquippedSlot{ StackedArrow2, None, 2, 2 },
    EquippedSlot{ StackedShield1, None, 3, 1 },
    EquippedSlot{ StackedShield2, None, 3, 2 },
};
static_assert(s_equippedSlots.size() == Game::MaxGuideEquippedImages);
static constexpr uint32_t PouchTypes = 4;
static constexpr uint32_t PouchRanks = 3;
static constexpr uint32_t EquippedIconPixels = 96;
static constexpr size_t EquippedIconCacheSize = 40;

// PauseMenuDataMgr's pouch is a list of items: +0x08 type, +0x14 equipped, +0x18 name
static constexpr uint32_t PauseMenuDataMgrInstance = 0x10469978;

struct EquippedState {
    std::mutex mutex;
    std::array<std::string, Game::MaxGuideEquippedImages> names;
    // a null icon is one the game couldn't load, so it isn't asked for again
    std::unordered_map<std::string, std::shared_ptr<const Game::GuideImage>> icons;
    std::string pending;
    Game::GuideEquipped published = {};
    uint32_t framesUntilScan = 0;
    bool bootFilesDone = false;
};
static EquippedState s_equipped;

struct LayoutIcon {
    Id id;
    std::string_view name;
};

static constexpr std::array s_layoutIcons = {
    LayoutIcon{ Sword, "timg/Nt_PauseIconL_00^s.bflim" },
    LayoutIcon{ Bow, "timg/Nt_PauseIconL_01^s.bflim" },
    LayoutIcon{ Shield, "timg/Nt_PauseIconL_02^s.bflim" },
    LayoutIcon{ Throw, "timg/Nt_PauseIconThrow_00^t.bflim" },
    LayoutIcon{ Horse, "timg/Ds_ShortCutHorseIcon_01^s.bflim" },
};

static std::span<const uint8_t> FindReceived(const std::vector<ReceivedFile>& files, std::string_view name) {
    for (const ReceivedFile& file : files) {
        if (file.name == name)
            return file.data;
    }
    return {};
}

static std::vector<uint8_t> Decompressed(std::span<const uint8_t> data) {
    return HasMagic(data, 0, "Yaz0") ? DecompressYaz0(data) : std::vector<uint8_t>(data.begin(), data.end());
}

static Game::GuideImage DecodeWhistlePicture() {
    int width = 0, height = 0, channels = 0;
    stbi_uc* pixels = stbi_load_from_memory(guide_whistle_picture, (int)sizeof(guide_whistle_picture), &width, &height, &channels, STBI_rgb_alpha);
    if (pixels == nullptr)
        return {};
    Game::GuideImage image = { (uint32_t)width, (uint32_t)height, std::vector<uint8_t>((size_t)width * height * 4), false };
    for (size_t i = 0; i < image.pixels.size(); i += 4) {
        const uint32_t alpha = pixels[i + 3];
        image.pixels[i + 0] = (uint8_t)(pixels[i + 0] * alpha / 255);
        image.pixels[i + 1] = (uint8_t)(pixels[i + 1] * alpha / 255);
        image.pixels[i + 2] = (uint8_t)(pixels[i + 2] * alpha / 255);
        image.pixels[i + 3] = (uint8_t)alpha;
    }
    stbi_image_free(pixels);
    image.picture = true;
    return image;
}

static std::vector<Game::GuideImage> Decode(std::vector<ReceivedFile> files) {
    const auto start = std::chrono::steady_clock::now();
    std::vector<Game::GuideImage> images(Count);

    for (const LayoutIcon& icon : s_layoutIcons)
        images[icon.id] = DecodeLayoutImage(FindReceived(files, icon.name));

    auto itemIcon = [&](Id id, std::string_view name) {
        images[id] = DecodeItemIcon(Decompressed(FindReceived(files, name)));
    };
    itemIcon(RemoteBomb, "UI/StockItem/Obj_RemoteBombBall.sbitemico");
    itemIcon(Magnesis, "UI/StockItem/Obj_Magnetglove.sbitemico");
    itemIcon(Stasis, "UI/StockItem/Obj_StopTimer.sbitemico");
    itemIcon(Cryonis, "UI/StockItem/Obj_IceMaker.sbitemico");
    itemIcon(Paraglider, "UI/StockItem/PlayerStole2.sbitemico");
    itemIcon(Slate, "UI/StockItem/Obj_DRStone_Get.sbitemico");

    for (const EquippedSlot& slot : s_equippedSlots)
        images[slot.id] = { EquippedIconPixels, EquippedIconPixels, {}, false, true, slot.fallback };
    images[Whistle] = DecodeWhistlePicture();

    const size_t loaded = (size_t)std::count_if(images.begin() + 1, images.end(), [](const Game::GuideImage& image) { return !image.pixels.empty(); });
    Log::print<INFO>("Decoded {} of {} guide icons from the game in {:.1f} ms", loaded, images.size() - 2 - s_equippedSlots.size(), std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count());
    return images;
}

static void ScanEquippedItems() {
    const uint32_t mgr = Guest::Get<uint32_t>(PauseMenuDataMgrInstance).getLE();
    std::array<std::array<std::string_view, PouchRanks + 1>, PouchTypes> found = {};
    std::array<uint32_t, PouchTypes> others = {};
    if (mgr != 0) {
        const uint32_t nodeOffset = Guest::Get<uint32_t>(mgr + 0x58).getLE();
        const uint32_t end = mgr + 0x4C - nodeOffset;
        uint32_t item = Guest::Get<uint32_t>(mgr + 0x50).getLE() - nodeOffset;
        for (int32_t index = 0; item != end && item + nodeOffset != 0 && index < 1024; index++) {
            const uint32_t type = Guest::Get<uint32_t>(item + 0x08).getLE();
            const uint32_t name = Guest::Get<uint32_t>(item + 0x18).getLE();
            if (type < PouchTypes && name != 0) {
                const std::string_view itemName = Guest::CString(name);
                std::array<std::string_view, PouchRanks + 1>& ranks = found[type];
                if (Guest::Get<uint8_t>(item + 0x14).getLE() != 0)
                    ranks[0] = itemName;
                else if (others[type] < PouchRanks && std::find(ranks.begin() + 1, ranks.begin() + 1 + others[type], itemName) == ranks.begin() + 1 + others[type])
                    ranks[1 + others[type]++] = itemName;
            }
            item = Guest::Get<uint32_t>(item + nodeOffset + 4).getLE() - nodeOffset;
        }
    }
    for (std::array<std::string_view, PouchRanks + 1>& ranks : found) {
        auto stacked = std::remove(ranks.begin() + 1, ranks.end(), ranks[0]);
        std::fill(stacked, ranks.end(), std::string_view());
    }
    for (size_t i = 0; i < s_equippedSlots.size(); i++) {
        const std::string_view name = found[s_equippedSlots[i].pouchType][s_equippedSlots[i].rank];
        if (s_equipped.names[i] != name)
            s_equipped.names[i] = name;
    }
}

static void PublishEquippedIcons() {
    Game::GuideEquipped next = s_equipped.published;
    bool changed = false;
    for (size_t i = 0; i < s_equippedSlots.size(); i++) {
        const auto icon = s_equipped.icons.find(s_equipped.names[i]);
        std::shared_ptr<const Game::GuideImage> pixels = icon != s_equipped.icons.end() ? icon->second : nullptr;
        changed |= next.images[i].pixels != pixels;
        next.images[i] = { s_equippedSlots[i].id, std::move(pixels) };
    }
    if (changed) {
        next.generation++;
        s_equipped.published = std::move(next);
    }
}

static void ForgetUnusedEquippedIcons() {
    if (s_equipped.icons.size() <= EquippedIconCacheSize)
        return;
    std::erase_if(s_equipped.icons, [](const auto& entry) { return std::find(s_equipped.names.begin(), s_equipped.names.end(), entry.first) == s_equipped.names.end(); });
}

// r3 = a path buffer, r4 = its size. Called by guideIcons.cpp every frame on the game thread, returns 1 when it should
// load the icon of an equipped item into the path and hand it over with hook_GuideIconFile
static void hook_GuideIconRequest(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;
    const uint32_t path = hCPU->gpr[3];
    const uint32_t capacity = hCPU->gpr[4];
    hCPU->gpr[3] = 0;

    std::scoped_lock lock(s_equipped.mutex);
    if (!s_equipped.bootFilesDone || !s_equipped.pending.empty() || path == 0)
        return;
    if (s_equipped.framesUntilScan > 0) {
        s_equipped.framesUntilScan--;
        return;
    }
    s_equipped.framesUntilScan = 10;
    ScanEquippedItems();
    PublishEquippedIcons();

    for (const std::string& name : s_equipped.names) {
        if (name.empty() || s_equipped.icons.contains(name))
            continue;
        const std::string file = fmt::format("UI/StockItem/{}.sbitemico", name);
        if (file.size() + 1 > capacity)
            continue;
        memcpy(Guest::HostPointer<char>(path), file.c_str(), file.size() + 1);
        s_equipped.pending = name;
        s_equipped.framesUntilScan = 0;
        hCPU->gpr[3] = 1;
        return;
    }
}

static void ReceiveEquippedIcon(uint32_t data, uint32_t size) {
    std::scoped_lock lock(s_equipped.mutex);
    if (s_equipped.pending.empty())
        return;
    std::shared_ptr<const Game::GuideImage> icon;
    if (data != 0 && size != 0) {
        Game::GuideImage image = DecodeItemIcon(Decompressed(std::span<const uint8_t>(Guest::HostPointer<const uint8_t>(data), size)));
        if (!image.pixels.empty())
            icon = std::make_shared<const Game::GuideImage>(std::move(image));
    }
    if (icon == nullptr)
        Log::print<WARNING>("The controls guide has no icon for {}, it shows a generic one", s_equipped.pending);
    ForgetUnusedEquippedIcons();
    s_equipped.icons[s_equipped.pending] = std::move(icon);
    s_equipped.pending.clear();
    PublishEquippedIcons();
}

// guideIcons.cpp hands over each file once at boot, then a null name once it's done, and later the equipped items' icons
static void hook_GuideIconFile(PPCInterpreter_t* hCPU) {
    hCPU->instructionPointer = hCPU->sprNew.LR;
    const uint32_t name = hCPU->gpr[3];
    const uint32_t data = hCPU->gpr[4];
    const uint32_t size = hCPU->gpr[5];

    bool bootFilesDone;
    {
        std::scoped_lock lock(s_equipped.mutex);
        bootFilesDone = s_equipped.bootFilesDone;
        if (name == 0)
            s_equipped.bootFilesDone = true;
    }
    if (bootFilesDone) {
        ReceiveEquippedIcon(data, size);
        return;
    }

    std::scoped_lock lock(s_receivedMutex);
    if (name == 0) {
        if (!s_decoded.valid())
            s_decoded = std::async(std::launch::async, &Decode, std::move(s_received));
        s_received = {};
        return;
    }
    if (data == 0 || size == 0) {
        Log::print<WARNING>("The game couldn't load {} for the controls guide", Guest::String(name));
        return;
    }
    const std::span<const uint8_t> bytes(Guest::HostPointer<const uint8_t>(data), size);
    if (HasMagic(bytes, 0, "SARC")) {
        for (const LayoutIcon& icon : s_layoutIcons) {
            const std::span<const uint8_t> file = FindSarcFile(bytes, icon.name);
            s_received.push_back({ std::string(icon.name), std::vector<uint8_t>(file.begin(), file.end()) });
        }
        return;
    }
    s_received.push_back({ Guest::String(name), std::vector<uint8_t>(bytes.begin(), bytes.end()) });
}

void RegisterHooks() {
    CemuHost::RegisterHook("hook_GuideIconFile", &hook_GuideIconFile);
    CemuHost::RegisterHook("hook_GuideIconRequest", &hook_GuideIconRequest);
}

Game::GuideEquipped GetEquipped() {
    std::scoped_lock lock(s_equipped.mutex);
    return s_equipped.published;
}

std::optional<std::vector<Game::GuideImage>> GetDecoded() {
    std::scoped_lock lock(s_receivedMutex);
    if (s_decoded.valid() && s_decoded.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        s_images = s_decoded.get();
    return s_images;
}
}
