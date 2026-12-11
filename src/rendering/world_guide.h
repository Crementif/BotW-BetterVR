#pragma once

#include "vk_backend.h"
#include "game/game.h"

class WorldGuide {
public:
    struct Billboard {
        glm::fvec3 center;
        glm::fvec3 right;
        glm::fvec3 up;
        float scale = 1.0f;
    };

    explicit WorldGuide(RND_VkBackend* backend);
    ~WorldGuide();

    void InitTextures(VkCommandBuffer cmdBuffer);
    bool Prepare(const std::array<XrView, 2>& views);
    void Render(VkCommandBuffer commandBuffer, const RND_VkBackend::RenderTarget& target, const XrView& view);

private:
    struct Glyph {
        glm::fvec2 uvMin = {};
        glm::fvec2 uvMax = {};
        glm::fvec2 offset = {};
        glm::fvec2 size = {};
        float advance = 0.0f;
        bool valid = false;
    };

    struct ImageSlot {
        glm::fvec2 uvMin = {};
        glm::fvec2 uvMax = {};
        float aspect = 1.0f;
        bool tinted = false;
        bool picture = false;
        bool valid = false;
        uint8_t fallback = 0;
        // the atlas cell an equipped item's icon is drawn into
        bool replaceable = false;
        glm::uvec2 cellOrigin = {};
        glm::uvec2 cellSize = {};
    };

    struct HoldRing {
        float alpha = 0.0f;
        float progress = 0.0f;
        uint8_t image = 0;
        uint8_t skipped = 0;
        std::array<uint8_t, 2> stack = {};
        uint32_t completions = 0;
        float flash = 1.0f;
        float side = 1.0f;
        bool held = false;
        bool hasHand = false;
        glm::fvec3 hand = {};
        // the guide card whose slot is being held, MaxGuideCards when none
        size_t card = Game::MaxGuideCards;
    };

    struct Vertex {
        glm::fvec3 position;
        glm::fvec2 uv;
        uint32_t color;
        glm::fvec4 shape;
        float kind;
    };

    void BakeGlyphs();
    void PackImages(const std::vector<Game::GuideImage>& images);
    glm::uvec2 BlitImage(const Game::GuideImage& image, glm::uvec2 origin, uint32_t maxPixels);
    void UpdateEquippedImages(std::chrono::steady_clock::time_point now);
    const ImageSlot* FindImage(uint8_t image) const;
    float IconRowWidth(const Game::GuideCard& card) const;
    float IconRowHeight(const Game::GuideCard& card) const;
    void LayoutCards();
    void CreatePipeline();
    const Glyph* FindGlyph(uint32_t codepoint) const;
    float MeasureText(const char* text, float scale) const;

    void AddQuad(const Billboard& frame, glm::fvec2 min, glm::fvec2 max, glm::fvec2 uvMin, glm::fvec2 uvMax, uint32_t color, const glm::fvec4& shape, float kind);
    void AddSoftBox(const Billboard& frame, glm::fvec2 halfSize, float radius, float feather, uint32_t color, float kind);
    void AddText(const Billboard& frame, glm::fvec2 baseline, const char* text, float scale, uint32_t color, float weight);
    void AddIcon(const Billboard& frame, glm::fvec2 center, const char* icon, float scale, uint32_t color);
    void AddIconRow(const Billboard& frame, glm::fvec2 left, const Game::GuideCard& card, float alpha);
    void AddRibbon(std::span<const glm::fvec3> points, std::span<const float> halfWidths, std::span<const uint32_t> colors, const glm::fvec3& headPos);
    void AddCards(const std::array<XrView, 2>& views, float dt, bool snap, float fade);
    void UpdateHoldRings(const std::array<XrView, 2>& views, float dt);
    void MatchHoldRingsToCards();
    glm::fvec2 HeldImageCenter(const Game::GuideCard& card, glm::fvec2 left, uint8_t image) const;
    void AddCardHoldRing(const Billboard& frame, glm::fvec2 left, size_t index, float fade);
    void AddCardHoldStack(const Billboard& frame, glm::fvec2 left, size_t index, float fade);
    void AddStackedImages(const Billboard& frame, glm::fvec2 center, float radius, float side, const HoldRing& ring, float alpha);
    void AddBehindArrow(const Billboard& frame, glm::fvec2 half, float side, float alpha, const glm::fvec3& headPos);
    void AddProgressRing(const Billboard& frame, glm::fvec2 center, float radius, float progress, float alpha, float flash);
    void AddHoldRings(const std::array<XrView, 2>& views, float fade);
    void AddZone(const glm::fvec3& zone, float radius, const glm::fvec3& headPos, float alpha, float proximity);
    void AddGuide(const std::array<XrView, 2>& views, std::chrono::steady_clock::time_point now, float dt);
    void AddArrowCount(const glm::fvec3& headPos, float dt);
    void FollowHead(const std::array<XrView, 2>& views, float dt, bool snap);
    glm::fvec3 LivePoint(const glm::fvec3& offset) const;
    void UpdateProximity(float dt);
    void UpdateGaze(const std::array<XrView, 2>& views, float dt);
    Billboard CardFrame(size_t index, const glm::fvec3& headPos) const;
    glm::fvec3 BodyPoint(const glm::fvec3& offset) const;
    glm::fvec3 ZonePoint(const Game::GuideCard& card) const;
    bool IsCardOff(const Game::GuideCard& card) const;

    RND_VkBackend* m_backend = nullptr;

    std::unique_ptr<VulkanTexture> m_glyphTexture;
    std::vector<uint8_t> m_glyphPixels;
    std::array<Glyph, 96> m_textGlyphs = {};
    std::array<Glyph, 64> m_iconGlyphs = {};
    float m_capHeight = 0.0f;

    std::unique_ptr<VulkanTexture> m_imageTexture;
    std::vector<uint8_t> m_imagePixels;
    std::vector<ImageSlot> m_imageSlots;
    std::atomic<bool> m_imagesPacked = false;
    std::atomic<bool> m_imagesUploaded = false;
    std::atomic<bool> m_imagesDirty = false;
    std::atomic<std::chrono::steady_clock::time_point> m_lastImageUpload = {};
    uint64_t m_equippedGeneration = 0;
    bool m_layoutUsesImages = false;

    VkSampler m_sampler = VK_NULL_HANDLE;
    VkShaderModule m_vertexShader = VK_NULL_HANDLE;
    VkShaderModule m_fragmentShader = VK_NULL_HANDLE;
    VkDescriptorSetLayout m_descriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorSet m_descriptorSet = VK_NULL_HANDLE;
    VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
    VkRenderPass m_renderPass = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;

    std::array<RND_VkBackend::HostBuffer, RND_VkBackend::kFrameContextCount> m_vertexBuffers = {};
    std::vector<Vertex> m_vertices;
    uint32_t m_vertexCount = 0;

    Game::Guide m_guide = {};
    std::array<glm::fvec2, Game::MaxGuideCards> m_halfSizes = {};
    std::array<float, Game::MaxGuideCards> m_titleWidths = {};
    std::array<float, Game::MaxGuideCards> m_hintWidths = {};
    uint64_t m_generation = 0;
    bool m_visible = false;
    std::chrono::steady_clock::time_point m_fadeStart = {};
    std::chrono::steady_clock::time_point m_lastPrepare = {};

    glm::fvec3 m_anchorPos = {};
    float m_anchorYaw = 0.0f;
    bool m_turning = false;
    bool m_moving = false;
    // where the head is right now, which the controls measure the slots from
    glm::fvec3 m_livePos = {};
    float m_liveYaw = 0.0f;
    std::array<float, Game::MaxGuideCards> m_proximity = {};

    Game::ArrowCount m_arrowCount = {};
    float m_arrowAlpha = 0.0f;
    std::array<XrSpaceLocation, 2> m_hands = {};
    Game::GuideLive m_live = {};
    std::array<float, Game::MaxGuideCards> m_gaze = {};
    std::array<HoldRing, 2> m_holdRings = {};
};
