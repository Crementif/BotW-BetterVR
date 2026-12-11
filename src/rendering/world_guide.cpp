#include "pch.h"

#include "world_guide.h"
#include "instance.h"
#include "utils/mod_settings.h"
#include "shaders_spirv.h"
#include "font_roboto.h"
#include "font_material_symbols.h"

#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include "imstb_truetype.h"

static constexpr float GlyphPixels = 56.0f;
static constexpr int GlyphPadding = 7;
static constexpr uint32_t AtlasWidth = 1024;
static constexpr uint32_t AtlasHeight = 1024;
static constexpr uint32_t ImageAtlasSize = 1024;
static constexpr uint32_t ImageMaxPixels = 128;
static constexpr uint32_t ImagePadding = 2;

static constexpr float TitleHeight = 0.022f;
static constexpr float HintHeight = 0.015f;
static constexpr float IconHeight = 0.026f;
static constexpr float IconGap = 0.008f;
static constexpr float LineGap = 0.009f;
static constexpr float LabelPadding = 0.014f;
static constexpr float ImageHeight = 0.034f;
static constexpr float ImageGap = 0.005f;
static constexpr float PictureHeight = 0.07f;
static constexpr float CardDistance = 2.0f;
static constexpr float CardReferenceDistance = 0.56f;
static constexpr float DockedMinDistance = 0.34f;

static constexpr float KindGlyph = 0.0f;
static constexpr float KindImage = 1.0f;
static constexpr float KindRibbon = 2.0f;
static constexpr float KindGlow = 3.0f;
static constexpr float KindSoftBox = 4.0f;
static constexpr float KindGlowBox = 5.0f;
static constexpr float KindRing = 6.0f;

static uint32_t Rgba(uint8_t r, uint8_t g, uint8_t b, float alpha);
static uint32_t Gold(float alpha) {
    return Rgba(240, 196, 92, alpha);
}
static uint32_t WarmWhite(float alpha) {
    return Rgba(255, 244, 225, alpha);
}

static uint32_t Rgba(uint8_t r, uint8_t g, uint8_t b, float alpha) {
    const uint32_t a = (uint32_t)std::lround(glm::clamp(alpha, 0.0f, 1.0f) * 255.0f);
    return (uint32_t)r | ((uint32_t)g << 8) | ((uint32_t)b << 16) | (a << 24);
}

static uint32_t NextCodepoint(const char*& text) {
    const uint8_t lead = (uint8_t)*text++;
    if (lead < 0x80)
        return lead;
    int extra = lead >= 0xF0 ? 3 : lead >= 0xE0 ? 2 : 1;
    uint32_t codepoint = lead & (0x3F >> extra);
    while (extra-- > 0 && (*text & 0xC0) == 0x80)
        codepoint = (codepoint << 6) | ((uint8_t)*text++ & 0x3F);
    return codepoint;
}

static glm::fmat4 ProjectionOf(const XrFovf& fov) {
    const float left = std::tan(fov.angleLeft);
    const float right = std::tan(fov.angleRight);
    const float up = std::tan(fov.angleUp);
    const float down = std::tan(fov.angleDown);
    constexpr float nearZ = 0.05f;
    constexpr float farZ = 100.0f;

    glm::fmat4 projection(0.0f);
    projection[0][0] = 2.0f / (right - left);
    projection[2][0] = (right + left) / (right - left);
    projection[1][1] = 2.0f / (down - up);
    projection[2][1] = (up + down) / (down - up);
    projection[2][2] = -farZ / (farZ - nearZ);
    projection[3][2] = -(farZ * nearZ) / (farZ - nearZ);
    projection[2][3] = -1.0f;
    return projection;
}

static glm::fvec3 HeadPositionOf(const std::array<XrView, 2>& views) {
    return (ToGLM(views[0].pose.position) + ToGLM(views[1].pose.position)) * 0.5f;
}

WorldGuide::WorldGuide(RND_VkBackend* backend): m_backend(backend) {
    checkAssert(m_backend != nullptr, "The world guide is missing its renderer backend!");
    const auto* dispatch = m_backend->GetDispatch();
    VkDevice device = m_backend->GetDevice();

    BakeGlyphs();
    m_glyphTexture = std::make_unique<VulkanTexture>(AtlasWidth, AtlasHeight, VK_FORMAT_R8_UNORM, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    m_imageTexture = std::make_unique<VulkanTexture>(ImageAtlasSize, ImageAtlasSize, VK_FORMAT_R8G8B8A8_UNORM, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);

    VkSamplerCreateInfo samplerInfo = { VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO };
    samplerInfo.magFilter = VK_FILTER_LINEAR;
    samplerInfo.minFilter = VK_FILTER_LINEAR;
    samplerInfo.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    samplerInfo.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.maxLod = 0.0f;
    checkVkResult(dispatch->CreateSampler(device, &samplerInfo, nullptr, &m_sampler), "Failed to create the world guide sampler!");

    m_vertexShader = m_backend->CreateShaderModule(world_guide_vert_spv, sizeof(world_guide_vert_spv));
    m_fragmentShader = m_backend->CreateShaderModule(world_guide_frag_spv, sizeof(world_guide_frag_spv));

    const std::array<VkDescriptorSetLayoutBinding, 2> bindings = {
        VkDescriptorSetLayoutBinding{ .binding = 0, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .descriptorCount = 1, .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT, .pImmutableSamplers = &m_sampler },
        VkDescriptorSetLayoutBinding{ .binding = 1, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .descriptorCount = 1, .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT, .pImmutableSamplers = &m_sampler }
    };
    VkDescriptorSetLayoutCreateInfo setLayoutInfo = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
    setLayoutInfo.bindingCount = (uint32_t)bindings.size();
    setLayoutInfo.pBindings = bindings.data();
    checkVkResult(dispatch->CreateDescriptorSetLayout(device, &setLayoutInfo, nullptr, &m_descriptorSetLayout), "Failed to create the world guide descriptor set layout!");

    const VkPushConstantRange pushConstantRange = {
        .stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
        .offset = 0,
        .size = sizeof(worldGuideSettings)
    };
    VkPipelineLayoutCreateInfo pipelineLayoutInfo = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &m_descriptorSetLayout;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &pushConstantRange;
    checkVkResult(dispatch->CreatePipelineLayout(device, &pipelineLayoutInfo, nullptr, &m_pipelineLayout), "Failed to create the world guide pipeline layout!");

    VkDescriptorSetAllocateInfo setAllocateInfo = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO };
    setAllocateInfo.descriptorPool = m_backend->GetDescriptorPool();
    setAllocateInfo.descriptorSetCount = 1;
    setAllocateInfo.pSetLayouts = &m_descriptorSetLayout;
    checkVkResult(dispatch->AllocateDescriptorSets(device, &setAllocateInfo, &m_descriptorSet), "Failed to allocate the world guide descriptor set!");

    const std::array<VkDescriptorImageInfo, 2> imageInfos = {
        VkDescriptorImageInfo{ .sampler = VK_NULL_HANDLE, .imageView = m_glyphTexture->GetImageView(), .imageLayout = VK_IMAGE_LAYOUT_GENERAL },
        VkDescriptorImageInfo{ .sampler = VK_NULL_HANDLE, .imageView = m_imageTexture->GetImageView(), .imageLayout = VK_IMAGE_LAYOUT_GENERAL }
    };
    std::array<VkWriteDescriptorSet, 2> writes = {};
    for (uint32_t i = 0; i < writes.size(); i++) {
        writes[i] = { VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
        writes[i].dstSet = m_descriptorSet;
        writes[i].dstBinding = i;
        writes[i].descriptorCount = 1;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[i].pImageInfo = &imageInfos[i];
    }
    dispatch->UpdateDescriptorSets(device, (uint32_t)writes.size(), writes.data(), 0, nullptr);

    m_vertices.reserve(16384);
    for (RND_VkBackend::HostBuffer& vertexBuffer : m_vertexBuffers)
        vertexBuffer = m_backend->CreateHostBuffer((uint32_t)(m_vertices.capacity() * sizeof(Vertex)), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
}

WorldGuide::~WorldGuide() {
    const auto* dispatch = m_backend->GetDispatch();
    VkDevice device = m_backend->GetDevice();

    m_backend->WaitForSubmittedWork();
    for (RND_VkBackend::HostBuffer& vertexBuffer : m_vertexBuffers)
        m_backend->DestroyHostBuffer(vertexBuffer);
    m_glyphTexture.reset();
    m_imageTexture.reset();

    if (m_pipeline != VK_NULL_HANDLE)
        dispatch->DestroyPipeline(device, m_pipeline, nullptr);
    if (m_pipelineLayout != VK_NULL_HANDLE)
        dispatch->DestroyPipelineLayout(device, m_pipelineLayout, nullptr);
    if (m_descriptorSetLayout != VK_NULL_HANDLE)
        dispatch->DestroyDescriptorSetLayout(device, m_descriptorSetLayout, nullptr);
    if (m_vertexShader != VK_NULL_HANDLE)
        dispatch->DestroyShaderModule(device, m_vertexShader, nullptr);
    if (m_fragmentShader != VK_NULL_HANDLE)
        dispatch->DestroyShaderModule(device, m_fragmentShader, nullptr);
    if (m_sampler != VK_NULL_HANDLE)
        dispatch->DestroySampler(device, m_sampler, nullptr);
}

void WorldGuide::BakeGlyphs() {
    const auto bakeStart = std::chrono::steady_clock::now();
    ImFontAtlas fontAtlas;
    fontAtlas.AddFontFromMemoryCompressedTTF(roboto_compressed_data, roboto_compressed_size, GlyphPixels);
    const unsigned char* robotoData = (const unsigned char*)fontAtlas.ConfigData.back().FontData;

    stbtt_fontinfo textFont = {};
    stbtt_fontinfo iconFont = {};
    checkAssert(stbtt_InitFont(&textFont, robotoData, stbtt_GetFontOffsetForIndex(robotoData, 0)) != 0, "Failed to read the world guide's text font!");
    checkAssert(stbtt_InitFont(&iconFont, material_symbols_data, stbtt_GetFontOffsetForIndex(material_symbols_data, 0)) != 0, "Failed to read the world guide's icon font!");
    const float textScale = stbtt_ScaleForPixelHeight(&textFont, GlyphPixels);
    const float iconScale = stbtt_ScaleForMappingEmToPixels(&iconFont, GlyphPixels);

    m_glyphPixels.assign((size_t)AtlasWidth * AtlasHeight, 0);
    int penX = 1;
    int penY = 1;
    int rowHeight = 0;

    auto bake = [&](const stbtt_fontinfo& font, float scale, uint32_t codepoint, Glyph& glyph) {
        int advance = 0;
        int leftBearing = 0;
        stbtt_GetCodepointHMetrics(&font, (int)codepoint, &advance, &leftBearing);
        glyph.advance = (float)advance * scale;
        glyph.valid = true;

        int width = 0;
        int height = 0;
        int offsetX = 0;
        int offsetY = 0;
        unsigned char* field = stbtt_GetCodepointSDF(&font, scale, (int)codepoint, GlyphPadding, 128, 128.0f / (float)GlyphPadding, &width, &height, &offsetX, &offsetY);
        if (field == nullptr)
            return;

        if (penX + width + 1 > (int)AtlasWidth) {
            penX = 1;
            penY += rowHeight + 1;
            rowHeight = 0;
        }
        if (penY + height + 1 > (int)AtlasHeight) {
            Log::print<WARNING>("The world guide's glyph atlas is full, U+{:04X} is left out", codepoint);
            stbtt_FreeSDF(field, nullptr);
            return;
        }

        for (int row = 0; row < height; row++)
            memcpy(&m_glyphPixels[(size_t)(penY + row) * AtlasWidth + penX], field + (size_t)row * width, (size_t)width);
        stbtt_FreeSDF(field, nullptr);

        glyph.uvMin = glm::fvec2((float)penX / AtlasWidth, (float)penY / AtlasHeight);
        glyph.uvMax = glm::fvec2((float)(penX + width) / AtlasWidth, (float)(penY + height) / AtlasHeight);
        glyph.offset = glm::fvec2((float)offsetX, (float)offsetY);
        glyph.size = glm::fvec2((float)width, (float)height);
        penX += width + 1;
        rowHeight = std::max(rowHeight, height);
    };

    for (uint32_t codepoint = 32; codepoint < 128; codepoint++)
        bake(textFont, textScale, codepoint, m_textGlyphs[codepoint - 32]);
    for (uint32_t codepoint = ICON_MIN_MS; codepoint <= ICON_MAX_MS && codepoint - ICON_MIN_MS < m_iconGlyphs.size(); codepoint++) {
        if (stbtt_FindGlyphIndex(&iconFont, (int)codepoint) != 0)
            bake(iconFont, iconScale, codepoint, m_iconGlyphs[codepoint - ICON_MIN_MS]);
    }

    int x0 = 0;
    int y0 = 0;
    int x1 = 0;
    int y1 = 0;
    stbtt_GetCodepointBox(&textFont, 'H', &x0, &y0, &x1, &y1);
    m_capHeight = (float)y1 * textScale;
    Log::print<INFO>("Baked the world guide's glyphs in {:.1f} ms", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - bakeStart).count());
}

void WorldGuide::InitTextures(VkCommandBuffer cmdBuffer) {
    m_glyphTexture->vkTransitionLayout(cmdBuffer, VK_IMAGE_LAYOUT_GENERAL);
    m_glyphTexture->vkUpload(cmdBuffer, m_glyphPixels.data(), m_glyphPixels.size());
    m_glyphPixels = {};
    m_imageTexture->vkTransitionLayout(cmdBuffer, VK_IMAGE_LAYOUT_GENERAL);
}

void WorldGuide::PackImages(const std::vector<Game::GuideImage>& images) {
    m_imagePixels.assign((size_t)ImageAtlasSize * ImageAtlasSize * 4, 0);
    m_imageSlots.assign(images.size(), {});
    uint32_t penX = ImagePadding;
    uint32_t penY = ImagePadding;
    uint32_t rowHeight = 0;
    for (size_t id = 0; id < images.size(); id++) {
        const Game::GuideImage& image = images[id];
        if (image.width == 0 || image.height == 0 || (!image.replaceable && image.pixels.size() < (size_t)image.width * image.height * 4))
            continue;
        const uint32_t step = (std::max(image.width, image.height) + ImageMaxPixels - 1) / ImageMaxPixels;
        const uint32_t width = image.width / step;
        const uint32_t height = image.height / step;
        if (penX + width + ImagePadding > ImageAtlasSize) {
            penX = ImagePadding;
            penY += rowHeight + ImagePadding * 2;
            rowHeight = 0;
        }
        if (penY + height + ImagePadding > ImageAtlasSize) {
            Log::print<WARNING>("The world guide's image atlas is full, image {} is left out", id);
            continue;
        }

        ImageSlot& slot = m_imageSlots[id];
        slot.fallback = image.fallback;
        slot.replaceable = image.replaceable;
        slot.cellOrigin = glm::uvec2(penX, penY);
        slot.cellSize = glm::uvec2(width, height);
        if (!image.replaceable) {
            BlitImage(image, slot.cellOrigin, ImageMaxPixels);
            slot.uvMin = glm::fvec2((float)penX / ImageAtlasSize, (float)penY / ImageAtlasSize);
            slot.uvMax = glm::fvec2((float)(penX + width) / ImageAtlasSize, (float)(penY + height) / ImageAtlasSize);
            slot.aspect = (float)width / (float)height;
            slot.tinted = image.tinted;
            slot.picture = image.picture;
            slot.valid = true;
        }
        penX += width + ImagePadding * 2;
        rowHeight = std::max(rowHeight, height);
    }
}

glm::uvec2 WorldGuide::BlitImage(const Game::GuideImage& image, glm::uvec2 origin, uint32_t maxPixels) {
    const uint32_t step = (std::max(image.width, image.height) + maxPixels - 1) / maxPixels;
    const uint32_t width = image.width / step;
    const uint32_t height = image.height / step;
    for (uint32_t y = 0; y < height; y++) {
        for (uint32_t x = 0; x < width; x++) {
            std::array<uint32_t, 4> sum = {};
            for (uint32_t sy = 0; sy < step; sy++) {
                for (uint32_t sx = 0; sx < step; sx++) {
                    const uint8_t* source = &image.pixels[((size_t)(y * step + sy) * image.width + x * step + sx) * 4];
                    for (size_t c = 0; c < 4; c++)
                        sum[c] += source[c];
                }
            }
            uint8_t* target = &m_imagePixels[((size_t)(origin.y + y) * ImageAtlasSize + origin.x + x) * 4];
            for (size_t c = 0; c < 4; c++)
                target[c] = (uint8_t)(sum[c] / (step * step));
        }
    }
    return glm::uvec2(width, height);
}

// the atlas only changes again once the last upload is surely done, its staging buffer is freed by the next upload
void WorldGuide::UpdateEquippedImages(std::chrono::steady_clock::time_point now) {
    if (!m_imagesPacked || !m_imagesUploaded || m_imagesDirty || now - m_lastImageUpload.load() < std::chrono::milliseconds(500))
        return;
    const Game::GuideEquipped equipped = Game::GetGuideEquipped();
    if (equipped.generation == m_equippedGeneration)
        return;
    m_equippedGeneration = equipped.generation;

    for (const Game::GuideEquippedImage& entry : equipped.images) {
        if (entry.image >= m_imageSlots.size() || !m_imageSlots[entry.image].replaceable)
            continue;
        ImageSlot& slot = m_imageSlots[entry.image];
        for (uint32_t y = 0; y < slot.cellSize.y; y++)
            std::fill_n(&m_imagePixels[((size_t)(slot.cellOrigin.y + y) * ImageAtlasSize + slot.cellOrigin.x) * 4], (size_t)slot.cellSize.x * 4, (uint8_t)0);
        const Game::GuideImage* image = entry.pixels.get();
        slot.valid = image != nullptr && image->width > 0 && image->height > 0 && image->pixels.size() >= (size_t)image->width * image->height * 4;
        if (!slot.valid)
            continue;
        const glm::uvec2 size = BlitImage(*image, slot.cellOrigin, std::max(slot.cellSize.x, slot.cellSize.y));
        slot.uvMin = glm::fvec2(slot.cellOrigin) / (float)ImageAtlasSize;
        slot.uvMax = glm::fvec2(slot.cellOrigin + size) / (float)ImageAtlasSize;
        slot.aspect = (float)size.x / (float)size.y;
        slot.tinted = false;
    }
    m_imagesDirty = true;
    LayoutCards();
}

const WorldGuide::ImageSlot* WorldGuide::FindImage(uint8_t image) const {
    if (!m_layoutUsesImages || image == 0 || image >= m_imageSlots.size())
        return nullptr;
    const ImageSlot& slot = m_imageSlots[image];
    if (!slot.valid)
        return slot.fallback != image ? FindImage(slot.fallback) : nullptr;
    return &slot;
}

float WorldGuide::IconRowWidth(const Game::GuideCard& card) const {
    float width = 0.0f;
    for (uint8_t image : card.images) {
        if (const ImageSlot* slot = FindImage(image))
            width += (width > 0.0f ? ImageGap : 0.0f) + (slot->picture ? PictureHeight : ImageHeight) * slot->aspect;
    }
    if (width > 0.0f)
        return width + IconGap;
    return card.icon != nullptr ? IconHeight + IconGap : 0.0f;
}

float WorldGuide::IconRowHeight(const Game::GuideCard& card) const {
    for (uint8_t image : card.images) {
        if (const ImageSlot* slot = FindImage(image))
            return slot->picture ? PictureHeight : ImageHeight;
    }
    return IconHeight;
}

void WorldGuide::AddIconRow(const Billboard& frame, glm::fvec2 left, const Game::GuideCard& card, float alpha) {
    bool drewImage = false;
    for (uint8_t image : card.images) {
        const ImageSlot* slot = FindImage(image);
        if (slot == nullptr)
            continue;
        const float height = slot->picture ? PictureHeight : ImageHeight;
        const float width = height * slot->aspect;
        const uint32_t color = slot->tinted ? Rgba(110, 215, 255, alpha) : Rgba(255, 255, 255, alpha);
        AddQuad(frame, glm::fvec2(left.x, left.y - height * 0.5f), glm::fvec2(left.x + width, left.y + height * 0.5f), slot->uvMin, slot->uvMax, color, glm::fvec4(0.0f), KindImage);
        left.x += width + ImageGap;
        drewImage = true;
    }
    if (!drewImage && card.icon != nullptr)
        AddIcon(frame, glm::fvec2(left.x + IconHeight * 0.5f, left.y), card.icon, IconHeight / GlyphPixels, Gold(alpha));
}

void WorldGuide::CreatePipeline() {
    const auto* dispatch = m_backend->GetDispatch();
    VkDevice device = m_backend->GetDevice();

    if (m_pipeline != VK_NULL_HANDLE) {
        m_backend->WaitForSubmittedWork();
        dispatch->DestroyPipeline(device, m_pipeline, nullptr);
        m_pipeline = VK_NULL_HANDLE;
    }

    const std::array<VkPipelineShaderStageCreateInfo, 2> stages = {
        VkPipelineShaderStageCreateInfo{ .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = m_vertexShader, .pName = "main" },
        VkPipelineShaderStageCreateInfo{ .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = m_fragmentShader, .pName = "main" }
    };

    const VkVertexInputBindingDescription vertexBinding = {
        .binding = 0,
        .stride = sizeof(Vertex),
        .inputRate = VK_VERTEX_INPUT_RATE_VERTEX
    };
    const std::array<VkVertexInputAttributeDescription, 5> vertexAttributes = {
        VkVertexInputAttributeDescription{ .location = 0, .binding = 0, .format = VK_FORMAT_R32G32B32_SFLOAT, .offset = offsetof(Vertex, position) },
        VkVertexInputAttributeDescription{ .location = 1, .binding = 0, .format = VK_FORMAT_R32G32_SFLOAT, .offset = offsetof(Vertex, uv) },
        VkVertexInputAttributeDescription{ .location = 2, .binding = 0, .format = VK_FORMAT_R8G8B8A8_UNORM, .offset = offsetof(Vertex, color) },
        VkVertexInputAttributeDescription{ .location = 3, .binding = 0, .format = VK_FORMAT_R32G32B32A32_SFLOAT, .offset = offsetof(Vertex, shape) },
        VkVertexInputAttributeDescription{ .location = 4, .binding = 0, .format = VK_FORMAT_R32_SFLOAT, .offset = offsetof(Vertex, kind) }
    };
    const VkPipelineVertexInputStateCreateInfo vertexInputState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1,
        .pVertexBindingDescriptions = &vertexBinding,
        .vertexAttributeDescriptionCount = (uint32_t)vertexAttributes.size(),
        .pVertexAttributeDescriptions = vertexAttributes.data()
    };

    const VkPipelineInputAssemblyStateCreateInfo inputAssemblyState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST
    };
    const VkPipelineViewportStateCreateInfo viewportState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1,
        .scissorCount = 1
    };
    const VkPipelineRasterizationStateCreateInfo rasterizationState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_NONE,
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
        .lineWidth = 1.0f
    };
    const VkPipelineMultisampleStateCreateInfo multisampleState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
    };
    const VkPipelineDepthStencilStateCreateInfo depthStencilState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable = VK_FALSE,
        .depthWriteEnable = VK_FALSE,
        .depthCompareOp = VK_COMPARE_OP_ALWAYS
    };
    const VkPipelineColorBlendAttachmentState blendAttachment = {
        .blendEnable = VK_TRUE,
        .srcColorBlendFactor = VK_BLEND_FACTOR_ONE,
        .dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
        .colorBlendOp = VK_BLEND_OP_ADD,
        .srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE,
        .dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
        .alphaBlendOp = VK_BLEND_OP_ADD,
        .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
    };
    const VkPipelineColorBlendStateCreateInfo colorBlendState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .attachmentCount = 1,
        .pAttachments = &blendAttachment
    };
    const std::array<VkDynamicState, 2> dynamicStates = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    const VkPipelineDynamicStateCreateInfo dynamicState = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = (uint32_t)dynamicStates.size(),
        .pDynamicStates = dynamicStates.data()
    };

    VkGraphicsPipelineCreateInfo createInfo = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO };
    createInfo.stageCount = (uint32_t)stages.size();
    createInfo.pStages = stages.data();
    createInfo.pVertexInputState = &vertexInputState;
    createInfo.pInputAssemblyState = &inputAssemblyState;
    createInfo.pViewportState = &viewportState;
    createInfo.pRasterizationState = &rasterizationState;
    createInfo.pMultisampleState = &multisampleState;
    createInfo.pDepthStencilState = &depthStencilState;
    createInfo.pColorBlendState = &colorBlendState;
    createInfo.pDynamicState = &dynamicState;
    createInfo.layout = m_pipelineLayout;
    createInfo.renderPass = m_renderPass;
    createInfo.subpass = 0;
    checkVkResult(dispatch->CreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &createInfo, nullptr, &m_pipeline), "Failed to create the world guide pipeline!");
}

const WorldGuide::Glyph* WorldGuide::FindGlyph(uint32_t codepoint) const {
    if (codepoint >= 32 && codepoint < 128)
        return m_textGlyphs[codepoint - 32].valid ? &m_textGlyphs[codepoint - 32] : nullptr;
    if (codepoint >= ICON_MIN_MS && codepoint - ICON_MIN_MS < m_iconGlyphs.size())
        return m_iconGlyphs[codepoint - ICON_MIN_MS].valid ? &m_iconGlyphs[codepoint - ICON_MIN_MS] : nullptr;
    return nullptr;
}

float WorldGuide::MeasureText(const char* text, float scale) const {
    float width = 0.0f;
    while (text != nullptr && *text != '\0') {
        if (const Glyph* glyph = FindGlyph(NextCodepoint(text)))
            width += glyph->advance * scale;
    }
    return width;
}

void WorldGuide::AddQuad(const Billboard& frame, glm::fvec2 min, glm::fvec2 max, glm::fvec2 uvMin, glm::fvec2 uvMax, uint32_t color, const glm::fvec4& shape, float kind) {
    auto corner = [&](float x, float y, float u, float v) {
        return Vertex{ frame.center + (frame.right * x + frame.up * y) * frame.scale, glm::fvec2(u, v), color, shape, kind };
    };
    const Vertex topLeft = corner(min.x, max.y, uvMin.x, uvMin.y);
    const Vertex topRight = corner(max.x, max.y, uvMax.x, uvMin.y);
    const Vertex bottomLeft = corner(min.x, min.y, uvMin.x, uvMax.y);
    const Vertex bottomRight = corner(max.x, min.y, uvMax.x, uvMax.y);
    m_vertices.push_back(topLeft);
    m_vertices.push_back(bottomLeft);
    m_vertices.push_back(topRight);
    m_vertices.push_back(topRight);
    m_vertices.push_back(bottomLeft);
    m_vertices.push_back(bottomRight);
}

void WorldGuide::AddSoftBox(const Billboard& frame, glm::fvec2 halfSize, float radius, float feather, uint32_t color, float kind) {
    const glm::fvec2 extent = halfSize + glm::fvec2(feather);
    AddQuad(frame, -extent, extent, glm::fvec2(-extent.x, extent.y), glm::fvec2(extent.x, -extent.y), color, glm::fvec4(halfSize, radius, feather), kind);
}

void WorldGuide::AddText(const Billboard& frame, glm::fvec2 baseline, const char* text, float scale, uint32_t color, float weight) {
    float penX = baseline.x;
    while (text != nullptr && *text != '\0') {
        const Glyph* glyph = FindGlyph(NextCodepoint(text));
        if (glyph == nullptr)
            continue;
        if (glyph->size.x > 0.0f) {
            const glm::fvec2 min(penX + glyph->offset.x * scale, baseline.y - (glyph->offset.y + glyph->size.y) * scale);
            const glm::fvec2 max(penX + (glyph->offset.x + glyph->size.x) * scale, baseline.y - glyph->offset.y * scale);
            AddQuad(frame, min, max, glyph->uvMin, glyph->uvMax, color, glm::fvec4(weight, 0.0f, 0.0f, 0.0f), KindGlyph);
        }
        penX += glyph->advance * scale;
    }
}

void WorldGuide::AddIcon(const Billboard& frame, glm::fvec2 center, const char* icon, float scale, uint32_t color) {
    const Glyph* glyph = icon != nullptr ? FindGlyph(NextCodepoint(icon)) : nullptr;
    if (glyph == nullptr || glyph->size.x <= 0.0f)
        return;
    const glm::fvec2 halfSize = glyph->size * scale * 0.5f;
    AddQuad(frame, center - halfSize, center + halfSize, glyph->uvMin, glyph->uvMax, color, glm::fvec4(0.0f), KindGlyph);
}

void WorldGuide::AddRibbon(std::span<const glm::fvec3> points, std::span<const float> halfWidths, std::span<const uint32_t> colors, const glm::fvec3& headPos) {
    constexpr float EdgeMargin = 0.0015f;
    auto edges = [&](size_t i, Vertex& left, Vertex& right) {
        const glm::fvec3 previous = points[i == 0 ? 0 : i - 1];
        const glm::fvec3 next = points[std::min(i + 1, points.size() - 1)];
        glm::fvec3 side = glm::cross(next - previous, headPos - points[i]);
        side = glm::length2(side) < 1e-10f ? glm::fvec3(1.0f, 0.0f, 0.0f) : glm::normalize(side);
        const float halfWidth = halfWidths[i];
        const float across = 1.0f + EdgeMargin / std::max(halfWidth, 0.0005f);
        left = Vertex{ points[i] + side * (halfWidth + EdgeMargin), glm::fvec2(-across, 0.0f), colors[i], glm::fvec4(0.0f), KindRibbon };
        right = Vertex{ points[i] - side * (halfWidth + EdgeMargin), glm::fvec2(across, 0.0f), colors[i], glm::fvec4(0.0f), KindRibbon };
    };

    for (size_t i = 0; i + 1 < points.size(); i++) {
        Vertex startLeft, startRight, endLeft, endRight;
        edges(i, startLeft, startRight);
        edges(i + 1, endLeft, endRight);
        m_vertices.push_back(startLeft);
        m_vertices.push_back(startRight);
        m_vertices.push_back(endLeft);
        m_vertices.push_back(endLeft);
        m_vertices.push_back(startRight);
        m_vertices.push_back(endRight);
    }
}

static WorldGuide::Billboard FacingHead(const glm::fvec3& center, const glm::fvec3& headPos);

void WorldGuide::AddZone(const glm::fvec3& zone, float radius, const glm::fvec3& headPos, float alpha, float proximity) {
    const Billboard frame = FacingHead(zone, headPos);

    const float ringRadius = std::min(radius * glm::mix(0.9f, 1.05f, proximity), glm::distance(zone, headPos) * 0.2f);
    AddSoftBox(frame, glm::fvec2(ringRadius), ringRadius, 0.003f, Rgba(6, 10, 16, 0.2f * alpha), KindSoftBox);
    AddQuad(frame, glm::fvec2(-ringRadius), glm::fvec2(ringRadius), glm::fvec2(-1.0f, 1.0f), glm::fvec2(1.0f, -1.0f), proximity > 0.5f ? Gold(glm::mix(0.35f, 0.95f, proximity) * alpha) : WarmWhite(glm::mix(0.35f, 0.95f, proximity) * alpha), glm::fvec4(1.0f, 0.88f, 0.0f, 0.0f), KindRing);
}

void WorldGuide::LayoutCards() {
    const float titleScale = TitleHeight / GlyphPixels;
    const float hintScale = HintHeight / GlyphPixels;
    m_layoutUsesImages = m_imagesUploaded;
    for (size_t i = 0; i < m_guide.count; i++) {
        const Game::GuideCard& card = m_guide.cards[i];
        const bool hasTitle = card.title != nullptr;
        const bool hasHint = card.hint != nullptr;
        m_titleWidths[i] = hasTitle ? IconRowWidth(card) + MeasureText(card.title, titleScale) : 0.0f;
        m_hintWidths[i] = hasHint ? MeasureText(card.hint, hintScale) : 0.0f;
        const float width = std::max(m_titleWidths[i], m_hintWidths[i]) + LabelPadding * 2.0f;
        const float height = (hasTitle ? IconRowHeight(card) : 0.0f) + (hasTitle && hasHint ? LineGap : 0.0f) + (hasHint ? HintHeight : 0.0f) + LabelPadding * 2.0f;
        m_halfSizes[i] = glm::fvec2(width, height) * 0.5f;
    }
}

// the cards stay put until you step or turn away, the zones follow the head like the controls do
void WorldGuide::FollowHead(const std::array<XrView, 2>& views, float dt, bool snap) {
    constexpr float StartTurning = glm::radians(65.0f);
    constexpr float StopTurning = glm::radians(8.0f);
    constexpr float StartMoving = 0.3f;
    constexpr float StopMoving = 0.03f;

    const glm::fvec3 headPos = HeadPositionOf(views);
    const glm::fvec3 forward = ToGLM(views[0].pose.orientation) * glm::fvec3(0.0f, 0.0f, -1.0f);
    if (forward.x * forward.x + forward.z * forward.z > 0.0001f)
        m_liveYaw = std::atan2(-forward.x, -forward.z);
    m_livePos = headPos;
    const float headYaw = m_liveYaw;
    if (snap) {
        m_anchorPos = headPos;
        m_anchorYaw = headYaw;
        m_turning = false;
        m_moving = false;
        return;
    }

    const float moved = glm::distance(headPos, m_anchorPos);
    if (moved > StartMoving)
        m_moving = true;
    else if (moved < StopMoving)
        m_moving = false;
    if (m_moving)
        m_anchorPos = glm::mix(m_anchorPos, headPos, 1.0f - std::exp(-dt * 4.0f));
    const float yawDelta = std::remainder(headYaw - m_anchorYaw, glm::two_pi<float>());
    if (std::abs(yawDelta) > StartTurning)
        m_turning = true;
    else if (std::abs(yawDelta) < StopTurning)
        m_turning = false;
    if (m_turning)
        m_anchorYaw += yawDelta * (1.0f - std::exp(-dt * 4.0f));
}

glm::fvec3 WorldGuide::BodyPoint(const glm::fvec3& offset) const {
    const glm::fvec3 forward(-std::sin(m_anchorYaw), 0.0f, -std::cos(m_anchorYaw));
    const glm::fvec3 right(-forward.z, 0.0f, forward.x);
    return m_anchorPos + right * offset.x + glm::fvec3(0.0f, offset.y, 0.0f) + forward * offset.z;
}

glm::fvec3 WorldGuide::LivePoint(const glm::fvec3& offset) const {
    const glm::fvec3 forward(-std::sin(m_liveYaw), 0.0f, -std::cos(m_liveYaw));
    const glm::fvec3 right(-forward.z, 0.0f, forward.x);
    return m_livePos + right * offset.x + glm::fvec3(0.0f, offset.y, 0.0f) + forward * offset.z;
}

glm::fvec3 WorldGuide::ZonePoint(const Game::GuideCard& card) const {
    if (card.anchorHand < 0)
        return LivePoint(card.zoneOffset);
    const XrSpaceLocation& hand = m_hands[card.anchorHand];
    return ToGLM(hand.pose.position) + ToGLM(hand.pose.orientation) * card.zoneOffset;
}

bool WorldGuide::IsCardOff(const Game::GuideCard& card) const {
    if (card.when == Game::GuideWhen::WeaponInHand)
        return !m_live.weaponInHand;
    if (card.when == Game::GuideWhen::NoWeaponInHand)
        return m_live.weaponInHand;
    if (card.when == Game::GuideWhen::BowDrawn)
        return !m_live.bowDrawn;
    if (card.when == Game::GuideWhen::NoBowDrawn)
        return m_live.bowDrawn;
    return false;
}

void WorldGuide::UpdateProximity(float dt) {
    const float blend = 1.0f - std::exp(-dt * 10.0f);
    for (size_t i = 0; i < m_guide.count; i++) {
        const Game::GuideCard& card = m_guide.cards[i];
        float target = 0.0f;
        if (card.zoneRadius > 0.0f && !IsCardOff(card)) {
            const glm::fvec3 zone = ZonePoint(card);
            for (size_t side = 0; side < m_hands.size(); side++) {
                if ((int)side != card.anchorHand && (m_hands[side].locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0)
                    target = std::max(target, 1.0f - glm::smoothstep(card.zoneRadius, card.zoneRadius * 2.0f, glm::distance(ToGLM(m_hands[side].pose.position), zone)));
            }
        }
        m_proximity[i] += (target - m_proximity[i]) * blend;
    }
}

void WorldGuide::UpdateGaze(const std::array<XrView, 2>& views, float dt) {
    const glm::fvec3 headPos = HeadPositionOf(views);
    const glm::fvec3 forward = ToGLM(views[0].pose.orientation) * glm::fvec3(0.0f, 0.0f, -1.0f);
    size_t best = m_guide.count;
    float bestAngle = std::numeric_limits<float>::max();
    for (size_t i = 0; i < m_guide.count; i++) {
        const Game::GuideCard& card = m_guide.cards[i];
        if (card.zoneRadius <= 0.0f || IsCardOff(card))
            continue;
        const glm::fvec3 toZone = ZonePoint(card) - headPos;
        const float distance = glm::length(toZone);
        if (distance < 1e-4f)
            continue;
        const float angle = std::acos(glm::clamp(glm::dot(toZone / distance, forward), -1.0f, 1.0f));
        const float allowed = std::min(std::atan(card.zoneRadius / distance), glm::radians(10.0f)) + glm::radians(m_gaze[i] > 0.5f ? 16.0f : 4.0f);
        if (angle < allowed && angle < bestAngle) {
            best = i;
            bestAngle = angle;
        }
    }
    for (size_t i = 0; i < m_guide.count; i++) {
        const float target = i == best ? 1.0f : 0.0f;
        m_gaze[i] += (target - m_gaze[i]) * (1.0f - std::exp(-dt * (target > m_gaze[i] ? 3.5f : 3.0f)));
    }
}

WorldGuide::Billboard WorldGuide::CardFrame(size_t index, const glm::fvec3& headPos) const {
    const Game::GuideCard& card = m_guide.cards[index];
    const glm::fvec3 resting = m_anchorPos + (BodyPoint(card.cardOffset) - m_anchorPos) * CardDistance;
    const float docking = card.zoneRadius > 0.0f ? glm::smoothstep(0.0f, 1.0f, m_gaze[index]) : 0.0f;
    glm::fvec3 center = resting;
    if (docking > 0.0f) {
        const glm::fvec3 zone = ZonePoint(card);
        glm::fvec3 docked = zone + FacingHead(zone, headPos).up * (card.zoneRadius * 0.8f + m_halfSizes[index].y + 0.01f);
        if (glm::distance(docked, headPos) < DockedMinDistance)
            docked = headPos + glm::normalize(docked - headPos) * DockedMinDistance;
        center = glm::mix(resting, docked, docking);
    }
    Billboard frame = FacingHead(center, headPos);
    frame.scale = glm::distance(center, headPos) / CardReferenceDistance;
    return frame;
}

bool WorldGuide::Prepare(const std::array<XrView, 2>& views) {
    m_vertexCount = 0;
    const auto now = std::chrono::steady_clock::now();
    const float dt = glm::clamp(std::chrono::duration<float>(now - m_lastPrepare).count(), 0.0f, 0.1f);
    m_lastPrepare = now;

    m_vertices.clear();
    AddGuide(views, now, dt);
    AddArrowCount(HeadPositionOf(views), dt);
    if (m_vertices.empty())
        return false;

    const uint32_t frameContextIndex = m_backend->GetFrameContextIndex();
    RND_VkBackend::HostBuffer& vertexBuffer = m_vertexBuffers[frameContextIndex];
    const uint32_t requiredBytes = (uint32_t)(m_vertices.size() * sizeof(Vertex));
    if (requiredBytes > vertexBuffer.capacity) {
        if (vertexBuffer.buffer != VK_NULL_HANDLE) {
            m_backend->WaitForSubmittedWork();
            m_backend->DestroyHostBuffer(vertexBuffer);
        }
        vertexBuffer = m_backend->CreateHostBuffer(std::max(requiredBytes, std::max(vertexBuffer.capacity * 2, 65536u)), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    }
    if (vertexBuffer.mapped == nullptr)
        return false;
    memcpy(vertexBuffer.mapped, m_vertices.data(), requiredBytes);
    m_vertexCount = (uint32_t)m_vertices.size();
    return true;
}

void WorldGuide::AddArrowCount(const glm::fvec3& headPos, float dt) {
    const Game::ArrowCount arrowCount = Game::GetArrowCount();
    const bool shown = arrowCount.shown && arrowCount.countShown;
    if (shown)
        m_arrowCount = arrowCount;
    m_arrowAlpha += ((shown ? arrowCount.alpha : 0.0f) - m_arrowAlpha) * (1.0f - std::exp(-dt * 14.0f));
    const float alpha = m_arrowAlpha * GetSettings().arrowCounterOpacity;
    if (alpha < 0.01f)
        return;

    const OpenXR::InputState input = VRManager::instance().XR->m_input.load();
    const XrSpaceLocation& bowHand = input.shared.poseLocation[OpenXR::EyeSide::LEFT];
    if ((bowHand.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) == 0)
        return;

    const glm::fvec3 handPos = ToGLM(bowHand.pose.position);
    const float distance = glm::distance(handPos, headPos);
    if (distance < 0.1f)
        return;

    std::array<char, 16> text = {};
    fmt::format_to_n(text.data(), text.size() - 1, "{}", m_arrowCount.count);

    // Keep the digits about one degree tall and grow the number away from the grip.
    const Billboard frame = FacingHead(handPos, headPos);
    const float digitHeight = distance * glm::radians(1.05f);
    const float textScale = digitHeight / m_capHeight;
    constexpr float GripClearance = 0.085f;
    const float left = -GripClearance - MeasureText(text.data(), textScale);
    const glm::fvec2 baseline(left, -0.045f - digitHeight * 0.5f);

    const uint32_t color = m_arrowCount.outOfArrows ? Rgba(255, 115, 95, alpha) : Rgba(255, 250, 230, alpha);
    AddText(frame, baseline, text.data(), textScale, Rgba(12, 14, 18, 0.85f * alpha), 0.18f);
    AddText(frame, baseline, text.data(), textScale, color, 0.04f);
}

void WorldGuide::AddGuide(const std::array<XrView, 2>& views, std::chrono::steady_clock::time_point now, float dt) {
    const Game::Guide guide = Game::GetGuide();

    if (!m_imagesPacked) {
        if (std::optional<std::vector<Game::GuideImage>> images = Game::GetGuideImages()) {
            PackImages(images.value());
            m_imagesPacked = true;
        }
    }

    bool snap = false;
    if (guide.generation != m_generation) {
        m_generation = guide.generation;
        if (guide.count > 0) {
            snap = !m_visible;
            m_guide = guide;
            m_visible = true;
            m_fadeStart = now;
            m_proximity = {};
            m_gaze = {};
            LayoutCards();
        }
        else if (m_visible) {
            m_visible = false;
            m_fadeStart = now;
        }
    }

    const float elapsed = std::chrono::duration<float>(now - m_fadeStart).count();
    const float fade = glm::smoothstep(0.0f, 1.0f, m_visible ? elapsed / 0.35f : 1.0f - elapsed / 0.4f);
    m_hands = VRManager::instance().XR->m_input.load().shared.poseLocation;
    UpdateEquippedImages(now);
    UpdateHoldRings(views, dt);
    const bool drawCards = fade > 0.0f && m_guide.count > 0;
    if (drawCards)
        AddCards(views, dt, snap, fade);
    else {
        for (HoldRing& ring : m_holdRings)
            ring.card = Game::MaxGuideCards;
    }
    AddHoldRings(views, drawCards ? fade : 0.0f);

}

glm::fvec2 WorldGuide::HeldImageCenter(const Game::GuideCard& card, glm::fvec2 left, uint8_t held) const {
    std::optional<glm::fvec2> center;
    float x = left.x;
    for (uint8_t image : card.images) {
        const ImageSlot* slot = FindImage(image);
        if (slot == nullptr)
            continue;
        const float width = ImageHeight * slot->aspect;
        if (!center.has_value() || image == held) {
            center = glm::fvec2(x + width * 0.5f, left.y);
            if (image == held)
                break;
        }
        x += width + ImageGap;
    }
    return center.value_or(glm::fvec2(left.x + IconHeight * 0.5f, left.y));
}

// circles the held slot's item in its card's icon row
void WorldGuide::AddCardHoldRing(const Billboard& frame, glm::fvec2 left, size_t index, float fade) {
    for (const HoldRing& ring : m_holdRings) {
        const float alpha = std::max(ring.alpha, ring.flash < 1.0f ? 1.0f - ring.flash : 0.0f) * fade;
        if (ring.card != index || alpha <= 0.01f)
            continue;
        AddProgressRing(frame, HeldImageCenter(m_guide.cards[index], left, ring.image), ImageHeight * 0.64f, ring.progress, alpha, ring.flash);
    }
}

void WorldGuide::AddCardHoldStack(const Billboard& frame, glm::fvec2 left, size_t index, float fade) {
    for (const HoldRing& ring : m_holdRings) {
        const float alpha = std::max(ring.alpha, ring.flash < 1.0f ? 1.0f - ring.flash : 0.0f) * fade;
        if (ring.card != index || alpha <= 0.01f)
            continue;
        const Game::GuideCard& card = m_guide.cards[index];
        AddStackedImages(frame, HeldImageCenter(card, left, ring.image), ImageHeight * 0.64f, card.cardOffset.x < 0.0f ? -1.0f : 1.0f, ring, alpha);
    }
}

// more of what the menu holds slides out from behind the held item as the hold fills
void WorldGuide::AddStackedImages(const Billboard& frame, glm::fvec2 center, float radius, float side, const HoldRing& ring, float alpha) {
    const float spread = glm::smoothstep(0.03f, 0.4f, ring.flash < 1.0f ? 1.0f : ring.progress);
    if (spread <= 0.0f)
        return;
    for (size_t k = ring.stack.size(); k-- > 0;) {
        const ImageSlot* slot = FindImage(ring.stack[k]);
        if (slot == nullptr)
            continue;
        const glm::fvec2 offset = center + glm::fvec2(side * (0.7f + 0.55f * (float)k), 0.5f + 0.4f * (float)k) * radius * spread;
        const Billboard shifted = { frame.center + (frame.right * offset.x + frame.up * offset.y) * frame.scale, frame.right, frame.up, frame.scale };
        const float discRadius = radius * (0.78f - 0.1f * (float)k);
        const float stackAlpha = alpha * spread * (1.0f - 0.3f * (float)k);
        AddSoftBox(shifted, glm::fvec2(discRadius), discRadius, 0.003f, Rgba(6, 10, 16, 0.6f * stackAlpha), KindSoftBox);
        const float half = discRadius * 0.75f;
        const glm::fvec2 extent = slot->aspect >= 1.0f ? glm::fvec2(half, half / slot->aspect) : glm::fvec2(half * slot->aspect, half);
        AddQuad(shifted, -extent, extent, slot->uvMin, slot->uvMax, slot->tinted ? Rgba(110, 215, 255, 0.9f * stackAlpha) : Rgba(255, 255, 255, 0.9f * stackAlpha), glm::fvec4(0.0f), KindImage);
    }
}

// a hook off the card's top that curls over its outer edge, for slots behind your shoulder
void WorldGuide::AddBehindArrow(const Billboard& frame, glm::fvec2 half, float side, float alpha, const glm::fvec3& headPos) {
    constexpr size_t SegmentCount = 16;
    const glm::fvec2 start(side * half.x * 0.35f, half.y + 0.008f);
    const glm::fvec2 control(side * (half.x + 0.022f), half.y + 0.042f);
    const glm::fvec2 end(side * (half.x + 0.03f), half.y * 0.15f);
    auto world = [&](glm::fvec2 p) { return frame.center + (frame.right * p.x + frame.up * p.y) * frame.scale; };

    const glm::fvec2 along = glm::normalize(end - control);
    const glm::fvec2 across(-along.y, along.x);
    // a dark stroke under the light one keeps it readable against the sky
    for (int pass = 0; pass < 2; pass++) {
        const float width = (pass == 0 ? 0.0032f : 0.0014f) * frame.scale;
        std::array<glm::fvec3, SegmentCount + 1> points = {};
        std::array<float, SegmentCount + 1> widths = {};
        std::array<uint32_t, SegmentCount + 1> colors = {};
        for (size_t s = 0; s <= SegmentCount; s++) {
            const float t = (float)s / (float)SegmentCount;
            const float strength = alpha * glm::mix(0.1f, 1.0f, t);
            points[s] = world((1.0f - t) * (1.0f - t) * start + 2.0f * (1.0f - t) * t * control + t * t * end);
            widths[s] = width;
            colors[s] = pass == 0 ? Rgba(6, 10, 16, 0.35f * strength) : WarmWhite(strength);
        }
        AddRibbon(points, widths, colors, headPos);

        for (float wing : { -1.0f, 1.0f }) {
            const std::array<glm::fvec3, 2> head = { world(end - along * 0.009f + across * (wing * 0.007f)), world(end) };
            const std::array<float, 2> headWidths = { width, width };
            const uint32_t color = pass == 0 ? Rgba(6, 10, 16, 0.35f * alpha) : WarmWhite(alpha);
            const std::array<uint32_t, 2> headColors = { color, color };
            AddRibbon(head, headWidths, headColors, headPos);
        }
    }
}

void WorldGuide::AddCards(const std::array<XrView, 2>& views, float dt, bool snap, float fade) {
    FollowHead(views, dt, snap);
    UpdateProximity(dt);
    UpdateGaze(views, dt);
    MatchHoldRingsToCards();

    if (m_layoutUsesImages != m_imagesUploaded)
        LayoutCards();

    const glm::fvec3 headPos = HeadPositionOf(views);
    const float titleScale = TitleHeight / GlyphPixels;
    const float hintScale = HintHeight / GlyphPixels;

    const std::array<glm::fvec2, Game::MaxGuideCards>& halfSizes = m_halfSizes;

    std::array<float, Game::MaxGuideCards> highlights = {};
    for (size_t i = 0; i < m_guide.count; i++)
        highlights[i] = std::max(m_proximity[i], m_gaze[i]);
    for (const HoldRing& ring : m_holdRings) {
        if (ring.card < m_guide.count)
            highlights[ring.card] = std::max(highlights[ring.card], std::max(ring.alpha, ring.flash < 1.0f ? 1.0f - ring.flash : 0.0f));
    }
    const float focus = glm::smoothstep(0.6f, 1.0f, *std::max_element(highlights.begin(), highlights.begin() + m_guide.count));
    std::array<float, Game::MaxGuideCards> cardAlphas = {};
    for (size_t i = 0; i < m_guide.count; i++)
        cardAlphas[i] = fade * glm::mix(1.0f, glm::mix(0.6f, 1.0f, highlights[i]), focus) * (IsCardOff(m_guide.cards[i]) ? 0.35f : 1.0f);

    for (size_t i = 0; i < m_guide.count; i++) {
        const Game::GuideCard& card = m_guide.cards[i];
        if (card.zoneRadius <= 0.0f || IsCardOff(card) || card.behindHead)
            continue;
        const glm::fvec3 zone = ZonePoint(card);
        if (card.showZone)
            AddZone(zone, card.zoneRadius, headPos, cardAlphas[i], highlights[i]);
        for (const HoldRing& ring : m_holdRings) {
            const float ringAlpha = std::max(ring.alpha, ring.flash < 1.0f ? 1.0f - ring.flash : 0.0f) * fade;
            if (ring.card == i && ringAlpha > 0.01f)
                AddProgressRing(FacingHead(zone, headPos), glm::fvec2(0.0f), std::min(card.zoneRadius * 0.9f, glm::distance(zone, headPos) * 0.2f), ring.progress, ringAlpha, ring.flash);
        }

        const Billboard frame = CardFrame(i, headPos);
        const glm::fvec3 toZone = zone - frame.center;
        const glm::fvec2 planar(glm::dot(toZone, frame.right), glm::dot(toZone, frame.up));
        const glm::fvec2 half = halfSizes[i] * frame.scale;
        const float reach = std::min(std::abs(planar.x) > 1e-5f ? half.x / std::abs(planar.x) : std::numeric_limits<float>::max(), std::abs(planar.y) > 1e-5f ? half.y / std::abs(planar.y) : std::numeric_limits<float>::max());
        if (reach >= 1.0f || reach == std::numeric_limits<float>::max())
            continue;

        const glm::fvec3 start = frame.center + (frame.right * planar.x + frame.up * planar.y) * reach;
        const glm::fvec3 end = zone - glm::normalize(zone - start) * card.zoneRadius * 0.5f;
        const glm::fvec3 control = (start + end) * 0.5f;

        constexpr size_t SegmentCount = 24;
        std::array<glm::fvec3, SegmentCount + 1> points = {};
        std::array<float, SegmentCount + 1> widths = {};
        std::array<uint32_t, SegmentCount + 1> colors = {};
        const float lineAlpha = glm::mix(0.25f, 0.7f, highlights[i]) * cardAlphas[i];
        for (size_t s = 0; s <= SegmentCount; s++) {
            const float t = (float)s / (float)SegmentCount;
            points[s] = (1.0f - t) * (1.0f - t) * start + 2.0f * (1.0f - t) * t * control + t * t * end;
            widths[s] = 0.0012f * frame.scale;
            colors[s] = WarmWhite(lineAlpha);
        }
        AddRibbon(points, widths, colors, headPos);
    }

    for (size_t i = 0; i < m_guide.count; i++) {
        const Game::GuideCard& card = m_guide.cards[i];
        const Billboard frame = CardFrame(i, headPos);
        const glm::fvec2 half = halfSizes[i];
        const float radius = std::min(half.x, half.y);
        const float cardAlpha = cardAlphas[i];

        AddSoftBox(frame, half, radius, 0.006f, Rgba(6, 10, 16, 0.62f * cardAlpha), KindSoftBox);
        if (highlights[i] > 0.01f)
            AddSoftBox(frame, half, radius, 0.0012f, Gold(0.9f * highlights[i] * cardAlpha), KindGlowBox);

        float top = half.y - LabelPadding;
        if (card.title != nullptr) {
            const float rowHeight = IconRowHeight(card);
            const float rowY = top - rowHeight * 0.5f;
            const float penX = -m_titleWidths[i] * 0.5f;
            AddCardHoldStack(frame, glm::fvec2(penX, rowY), i, fade);
            AddIconRow(frame, glm::fvec2(penX, rowY), card, cardAlpha);
            AddCardHoldRing(frame, glm::fvec2(penX, rowY), i, fade);
            AddText(frame, glm::fvec2(penX + IconRowWidth(card), rowY - m_capHeight * titleScale * 0.5f), card.title, titleScale, Rgba(255, 255, 255, cardAlpha), 0.05f);
            top -= rowHeight + LineGap;
        }
        if (card.hint != nullptr) {
            const float rowY = top - HintHeight * 0.5f;
            AddText(frame, glm::fvec2(-m_hintWidths[i] * 0.5f, rowY - m_capHeight * hintScale * 0.5f), card.hint, hintScale, Rgba(196, 210, 224, 0.85f * cardAlpha), 0.0f);
        }
        if (card.behindHead && !IsCardOff(card))
            AddBehindArrow(frame, half, card.cardOffset.x < 0.0f ? -1.0f : 1.0f, glm::mix(0.45f, 0.95f, highlights[i]) * cardAlpha, headPos);
    }
}

static constexpr float HoldFlashSeconds = 0.35f;

void WorldGuide::UpdateHoldRings(const std::array<XrView, 2>& views, float dt) {
    m_live = Game::GetGuideLive();
    const std::array<Game::GuideHold, 2>& holds = m_live.holds;
    const OpenXR::InputState input = VRManager::instance().XR->m_input.load();
    const glm::fvec3 headPos = HeadPositionOf(views);
    const glm::fvec3 right = ToGLM(views[0].pose.orientation) * glm::fvec3(1.0f, 0.0f, 0.0f);

    for (size_t side = 0; side < m_holdRings.size(); side++) {
        HoldRing& ring = m_holdRings[side];
        const Game::GuideHold& hold = holds[side];
        if (hold.completions != ring.completions) {
            ring.flash = ring.alpha > 0.01f ? 0.0f : 1.0f;
            ring.completions = hold.completions;
            ring.progress = 1.0f;
        }
        else if (ring.flash < 1.0f)
            ring.flash = std::min(1.0f, ring.flash + dt / HoldFlashSeconds);

        const XrSpaceLocation& hand = input.shared.poseLocation[side];
        const bool handValid = (hand.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
        const bool showing = hold.active && hold.progress > 0.0f;
        if (showing) {
            if (!ring.held && ring.alpha <= 0.01f && ring.flash >= 1.0f)
                ring.side = handValid ? (glm::dot(ToGLM(hand.pose.position) - headPos, right) < 0.0f ? -1.0f : 1.0f) : (side == 0 ? -1.0f : 1.0f);
            ring.alpha = std::min(1.0f, ring.alpha + dt * 12.0f);
            ring.progress = hold.progress;
            ring.image = hold.image;
            ring.skipped = hold.skipped;
            ring.stack = hold.stack;
            ring.hasHand = handValid;
            if (handValid)
                ring.hand = ToGLM(hand.pose.position);
        }
        else {
            // a hold let go early drains back out instead of vanishing
            if (ring.flash >= 1.0f)
                ring.progress = std::max(0.0f, ring.progress - dt * 4.0f);
            ring.alpha = std::max(0.0f, ring.alpha - dt * 8.0f);
        }
        ring.held = showing;
    }
}

void WorldGuide::MatchHoldRingsToCards() {
    for (HoldRing& ring : m_holdRings) {
        if (!ring.held)
            continue;
        ring.card = Game::MaxGuideCards;
        if (!ring.hasHand)
            continue;
        float best = std::numeric_limits<float>::max();
        for (size_t i = 0; i < m_guide.count; i++) {
            const Game::GuideCard& card = m_guide.cards[i];
            if (card.zoneRadius <= 0.0f || IsCardOff(card))
                continue;
            const float distance = glm::distance(ring.hand, ZonePoint(card));
            if (distance < card.zoneRadius * 2.5f && distance < best) {
                best = distance;
                ring.card = i;
            }
        }
    }
}

void WorldGuide::AddProgressRing(const Billboard& frame, glm::fvec2 center, float radius, float progress, float alpha, float flash) {
    AddQuad(frame, center - glm::fvec2(radius), center + glm::fvec2(radius), glm::fvec2(-1.0f, 1.0f), glm::fvec2(1.0f, -1.0f), Gold(alpha), glm::fvec4(flash < 1.0f ? 1.0f : progress, 0.8f, 0.25f, 0.0f), KindRing);
    if (flash < 1.0f) {
        const float flashRadius = radius * (1.0f + 0.4f * flash);
        AddQuad(frame, center - glm::fvec2(flashRadius), center + glm::fvec2(flashRadius), glm::fvec2(-1.0f, 1.0f), glm::fvec2(1.0f, -1.0f), WarmWhite((1.0f - flash) * (1.0f - flash)), glm::fvec4(1.0f, 0.86f, 0.0f, 0.5f), KindRing);
    }
}

// off to the side of the reaching hand, the shoulder slots are behind the head; the guide shows it on its card instead
void WorldGuide::AddHoldRings(const std::array<XrView, 2>& views, float fade) {
    constexpr float RingRadius = 0.022f;
    const glm::fvec3 headPos = HeadPositionOf(views);
    const glm::fquat headRotation = ToGLM(views[0].pose.orientation);
    const glm::fvec3 forward = headRotation * glm::fvec3(0.0f, 0.0f, -1.0f);
    const glm::fvec3 right = headRotation * glm::fvec3(1.0f, 0.0f, 0.0f);
    const glm::fvec3 up = headRotation * glm::fvec3(0.0f, 1.0f, 0.0f);

    for (const HoldRing& ring : m_holdRings) {
        const float flashing = ring.flash < 1.0f ? 1.0f - ring.flash : 0.0f;
        const float shownInGuide = ring.card < m_guide.count ? fade : 0.0f;
        const float alpha = std::max(ring.alpha, flashing) * (1.0f - shownInGuide);
        if (alpha <= 0.01f)
            continue;

        const Billboard frame = FacingHead(headPos + forward * 0.55f + right * (ring.side * 0.15f) - up * 0.11f, headPos);
        AddStackedImages(frame, glm::fvec2(0.0f), RingRadius, ring.side, ring, alpha);
        AddSoftBox(frame, glm::fvec2(RingRadius), RingRadius, 0.005f, Rgba(6, 10, 16, 0.45f * alpha), KindSoftBox);
        AddProgressRing(frame, glm::fvec2(0.0f), RingRadius, ring.progress, alpha, ring.flash);
        if (const ImageSlot* slot = FindImage(ring.image)) {
            const float half = RingRadius * 0.58f;
            const glm::fvec2 extent = slot->aspect >= 1.0f ? glm::fvec2(half, half / slot->aspect) : glm::fvec2(half * slot->aspect, half);
            AddQuad(frame, -extent, extent, slot->uvMin, slot->uvMax, slot->tinted ? Rgba(110, 215, 255, 0.85f * alpha) : Rgba(255, 255, 255, 0.85f * alpha), glm::fvec4(0.0f), KindImage);
        }
        // the item this slot opens in the other case, small and faded on the outer side
        if (const ImageSlot* slot = FindImage(ring.skipped)) {
            const float discRadius = RingRadius * 0.6f;
            const glm::fvec2 center(ring.side * RingRadius * 1.8f, -RingRadius * 0.35f);
            const Billboard skippedFrame = { frame.center + (frame.right * center.x + frame.up * center.y) * frame.scale, frame.right, frame.up, frame.scale };
            AddSoftBox(skippedFrame, glm::fvec2(discRadius), discRadius, 0.003f, Rgba(6, 10, 16, 0.45f * alpha), KindSoftBox);
            const float half = discRadius * 0.75f;
            const glm::fvec2 extent = slot->aspect >= 1.0f ? glm::fvec2(half, half / slot->aspect) : glm::fvec2(half * slot->aspect, half);
            AddQuad(skippedFrame, -extent, extent, slot->uvMin, slot->uvMax, slot->tinted ? Rgba(110, 215, 255, 0.4f * alpha) : Rgba(255, 255, 255, 0.4f * alpha), glm::fvec4(0.0f), KindImage);
        }
    }
}

static WorldGuide::Billboard FacingHead(const glm::fvec3& center, const glm::fvec3& headPos) {
    const glm::fvec3 toHead = headPos - center;
    const glm::fvec3 normal = glm::length2(toHead) < 1e-6f ? glm::fvec3(0.0f, 0.0f, 1.0f) : glm::normalize(toHead);
    glm::fvec3 right = glm::cross(glm::fvec3(0.0f, 1.0f, 0.0f), normal);
    right = glm::length2(right) < 1e-6f ? glm::fvec3(1.0f, 0.0f, 0.0f) : glm::normalize(right);
    return { center, right, glm::cross(normal, right) };
}

void WorldGuide::Render(VkCommandBuffer commandBuffer, const RND_VkBackend::RenderTarget& target, const XrView& view) {
    if (m_vertexCount == 0)
        return;

    const auto* dispatch = m_backend->GetDispatch();
    if (VkRenderPass renderPass = m_backend->AcquireRenderPass(target.colorFormat, target.depthFormat, true); renderPass != m_renderPass || m_pipeline == VK_NULL_HANDLE) {
        m_renderPass = renderPass;
        CreatePipeline();
    }

    const RND_VkBackend::HostBuffer& vertexBuffer = m_vertexBuffers[m_backend->GetFrameContextIndex()];
    if (vertexBuffer.buffer == VK_NULL_HANDLE)
        return;

    const glm::fmat4 viewMatrix = glm::inverse(ToMat4(ToGLM(view.pose.position), ToGLM(view.pose.orientation)));
    const worldGuideSettings settings = {
        .viewProjection = ProjectionOf(view.fov) * viewMatrix,
        .srgbEncode = target.srgbEncodeInShader ? 1.0f : 0.0f,
    };

    if (m_imagesPacked && (!m_imagesUploaded || m_imagesDirty)) {
        m_imageTexture->vkUpload(commandBuffer, m_imagePixels.data(), m_imagePixels.size());
        m_lastImageUpload = std::chrono::steady_clock::now();
        m_imagesUploaded = true;
        m_imagesDirty = false;
    }

    VkRenderPassBeginInfo beginInfo = { VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO };
    beginInfo.renderPass = m_renderPass;
    beginInfo.framebuffer = m_backend->AcquireFramebuffer(m_renderPass, target.colorView, target.depthView, target.extent);
    beginInfo.renderArea = { { 0, 0 }, target.extent };
    dispatch->CmdBeginRenderPass(commandBuffer, &beginInfo, VK_SUBPASS_CONTENTS_INLINE);

    const VkViewport viewport = { 0.0f, 0.0f, (float)target.extent.width, (float)target.extent.height, 0.0f, 1.0f };
    const VkRect2D scissor = { { 0, 0 }, target.extent };
    dispatch->CmdSetViewport(commandBuffer, 0, 1, &viewport);
    dispatch->CmdSetScissor(commandBuffer, 0, 1, &scissor);

    const VkDeviceSize offset = 0;
    dispatch->CmdBindPipeline(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline);
    dispatch->CmdBindVertexBuffers(commandBuffer, 0, 1, &vertexBuffer.buffer, &offset);
    dispatch->CmdBindDescriptorSets(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipelineLayout, 0, 1, &m_descriptorSet, 0, nullptr);
    dispatch->CmdPushConstants(commandBuffer, m_pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(settings), &settings);
    dispatch->CmdDraw(commandBuffer, m_vertexCount, 1, 0, 0);
    dispatch->CmdEndRenderPass(commandBuffer);
}
