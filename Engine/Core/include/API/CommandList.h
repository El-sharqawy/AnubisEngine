#pragma once

#include "Pipeline.h"
#include "Buffer.h"
#include "Material.h"
#include "CoreTypes.h"

/**
 * @brief Structure matching the layout required for indirect indexed draw calls
 *        (e.g., glDrawElementsIndirect, vkCmdDrawIndexedIndirect).
 */
struct SDrawIndexedIndirectCommand
{
    // Number of indices to draw for a single instance.
    uint32_t indexCount = 0;    // VK: indexCount    | GL: count

    // Number of instances to draw (1 if not instanced).
    uint32_t instanceCount = 1; // VK: instanceCount | GL: instanceCount

    // Byte offset into the index buffer, expressed as element count (firstIndex * sizeof(IndexType)).
    uint32_t firstIndex = 0;    // VK: firstIndex    | GL: firstIndex

    // Constant value added to each index value read from the index buffer prior to indexing into vertex arrays.
    int32_t vertexOffset = 0;  // VK: vertexOffset  | GL: baseVertex

    // Starting instance offset. Added to gl_InstanceID (Vulkan/GLSL) or used as starting index into per-instance vertex buffers.
    uint32_t firstInstance = 0; // VK: firstInstance | GL: baseInstance
};

static_assert(sizeof(SDrawIndexedIndirectCommand) == 20, "Indirect command layout mismatch");
using DrawIndexedIndirectCommand = SDrawIndexedIndirectCommand;

class ICommandList
{
public:
    virtual ~ICommandList() = default;

    virtual void Begin() = 0;
    virtual void End() = 0;

    virtual void SetViewport(const SViewport& vp) = 0;
    virtual void SetScissor(const SRect2D& rect) = 0;

    virtual void BindPipeline(IPipeline* pipeline) = 0;
    virtual void BindVertexBuffer(IBuffer* buffer, uint64_t offset = 0) = 0;
    virtual void BindIndexBuffer(IBuffer* buffer, EIndexType type, uint64_t offset = 0) = 0;

    virtual void BindMaterial(IMaterial* material, uint32_t frameIndex) = 0;

    virtual void PushConstants(const void* data, uint32_t size, uint32_t offset = 0) = 0;

    virtual void DrawIndexed(uint32_t indexCount,
        uint32_t instanceCount = 1,
        uint32_t firstIndex = 0,
        int32_t vertexOffset = 0,
        uint32_t firstInstance = 0) = 0;

    virtual void DrawIndexedIndirect(
        IBuffer* indirectBuffer,
        uint64_t offset,
        uint32_t drawCount,
        uint32_t stride = sizeof(SDrawIndexedIndirectCommand)) = 0;
};
