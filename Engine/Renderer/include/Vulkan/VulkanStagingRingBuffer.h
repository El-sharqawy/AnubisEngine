#pragma once

#include <vulkan/vulkan.h>
#include <cstdint>
#include <vector>

struct SStagingAllocation
{
	VkBuffer buffer = VK_NULL_HANDLE;			/**< Source staging VkBuffer containing the allocation. */
	VkDeviceSize offset = 0;					/**< Byte offset from the start of buffer for copy commands. */
	void* pMapped = nullptr;					/**< CPU write pointer at offset inside the persistent mapping. */
	VkDeviceSize consumedBytes = 0;				/**< Total bytes charged, including alignment and wrap padding. */
	bool valid = false;							/**< True if the allocation succeeded and is safe to use. */
};

/**
 * @brief Persistently mapped circular staging buffer for CPU-to-GPU transfers.
 *
 * Eliminates per-upload VkBuffer/VkDeviceMemory allocations for buffers and textures.
 */
class CVulkanStagingRingBuffer
{
public:
	CVulkanStagingRingBuffer() = default;
	~CVulkanStagingRingBuffer() = default;

	CVulkanStagingRingBuffer(const CVulkanStagingRingBuffer&) = delete;
	CVulkanStagingRingBuffer& operator=(const CVulkanStagingRingBuffer&) = delete;

	/**
	 * @brief Creates and maps a persistent staging ring buffer.
	 * @param device Logical Vulkan device owning the buffer and memory.
	 * @param physicalDevice Physical device queried for limits and host-visible memory types.
	 * @param capacityBytes Total byte capacity of the ring buffer.
	 * @param framesInFlight Number of frame slots tracked for per-frame usage accounting.
	 *
	 * @return: true on successful allocation and mapping, false otherwise.
	 */
	bool Initialize(VkDevice device, VkPhysicalDevice physicalDevice, VkDeviceSize capacityBytes, uint32_t framesInFlight);
	
	/**
	 * @brief Unmaps, frees, and resets all staging ring buffer state.
	 */
	void Destroy();

	/**
	 * @brief Reserves an aligned sub-region in the ring buffer.
	 * @param size Requested allocation size in bytes.
	 * @param alignment Required byte alignment for the returned offset.
	 *
	 * @return Populated SStagingAllocation with valid set on success, or zeroed struct on failure.
	 */
	SStagingAllocation Allocate(VkDeviceSize size, VkDeviceSize alignment = 16);

	/**
	 * @brief Releases synchronous staging bytes and advances the tail.
	 * @param consumedBytes Number of bytes to reclaim from the active frame accounting.
	 */
	void ReleaseSync(VkDeviceSize consumedBytes);

	/**
	 * @brief Selects the frame-in-flight slot for new allocations.
	 * @param frameIndex Frame index to wrap against the tracked frame-slot count.
	 */
	void SetActiveFrame(uint32_t frameIndex);

	/**
	 * @brief Reclaims staging bytes recorded for a finished frame.
	 * @param frameIndex Completed frame index whose tracked bytes should be freed.
	 */
	void OnFrameCompleted(uint32_t frameIndex);

	/**
	 * @brief Returns the total byte capacity of the staging ring buffer.
	 * @return Capacity in bytes.
	 */
	VkDeviceSize GetCapacity() const { return m_vkCapacity; }

	/**
	 * @brief Returns the minimum alignment required for staged image/buffer copies.
	 * @return Alignment boundary in bytes.
	 */
	VkDeviceSize GetImageCopyAlignment() const { return m_vkImageCopyAlignment; }

	/**
	 * @brief Checks whether the staging buffer has been initialized.
	 * @return true if m_vkBuffer is non-null, false otherwise.
	 */
	bool IsInitialized() const { return m_vkBuffer != VK_NULL_HANDLE; }

private:

	/**
	 * @brief Finds a Vulkan memory type matching filter and flags.
	 * @param physicalDevice Physical device whose memory properties are queried.
	 * @param typeFilter Bitmask of acceptable memory type indices.
	 * @param properties Required VkMemoryPropertyFlags bits.
	 *
	 * @return Matching memory type index, or UINT32_MAX if none satisfies the request.
	 */
	uint32_t FindMemoryType(VkPhysicalDevice physicalDevice, uint32_t typeFilter, VkMemoryPropertyFlags properties) const;

	/**
	 * @brief Rounds a device size up to a power-of-two alignment.
	 * @param value Byte offset or size to align.
	 * @param alignment Power-of-two alignment boundary.
	 *
	 * @return Smallest multiple of @alignment greater than or equal to @value.
	 */
	static VkDeviceSize AlignUp(VkDeviceSize value, VkDeviceSize alignment);

private:
	VkDevice m_vkDevice = VK_NULL_HANDLE;				/**< Owning logical Vulkan device handle. */
	VkBuffer m_vkBuffer = VK_NULL_HANDLE;				/**< Staging buffer created with VK_BUFFER_USAGE_TRANSFER_SRC_BIT. */
	VkDeviceMemory m_vkMemory = VK_NULL_HANDLE;			/**< Host-visible, host-coherent device memory backing m_vkBuffer. */
	void* m_pMappedData = nullptr;						/**< Persistent CPU mapping to offset 0 of m_vkMemory. */

	VkDeviceSize m_vkCapacity = 0;						/**< Total byte capacity of the staging buffer. */
	VkDeviceSize m_vkHead = 0;							/**< Next write offset; advances and wraps modulo m_vkCapacity. */
	VkDeviceSize m_vkTail = 0;							/**< Oldest unreclaimed offset; advances as bytes are released. */
	VkDeviceSize m_vkUsedBytes = 0;						/**< Reserved bytes not yet released (includes padding). */
	VkDeviceSize m_vkImageCopyAlignment = 16;			/**< Copy offset alignment (max of 16 and optimalBufferCopyOffsetAlignment). */

	uint32_t m_uiCurrentFrame = 0;						/**< Active frame-in-flight slot charged by Allocate and ReleaseSync. */
	std::vector<VkDeviceSize> m_vFrameBytesUsed;		/**< Per-frame-slot byte totals reclaimed by OnFrameCompleted. */
};
