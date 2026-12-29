#include "Vulkan/VulkanStagingRingBuffer.h"
#include "Vulkan/VulkanUtils.h"
#include "Logging/LogManager.h"

#include <algorithm>
#include <cassert>

// [0 ....................head ................tail ....................capacity )
// ^ (free / or wrapped) ^ (allocated, waiting on GPU) ^ (free)

/**
 * @brief Creates and maps a persistent staging ring buffer.
 * @param device Logical Vulkan device owning the buffer and memory.
 * @param physicalDevice Physical device queried for limits and host-visible memory types.
 * @param capacityBytes Total byte capacity of the ring buffer.
 * @param framesInFlight Number of frame slots tracked for per-frame usage accounting.
 *
 * @return: true on successful allocation and mapping, false otherwise.
 */
bool CVulkanStagingRingBuffer::Initialize(VkDevice device, VkPhysicalDevice physicalDevice, VkDeviceSize capacityBytes, uint32_t framesInFlight)
{
	assert(device != VK_NULL_HANDLE);
	assert(physicalDevice != VK_NULL_HANDLE);
	assert(capacityBytes > 0);
	assert(framesInFlight > 0);

	m_vkDevice = device;
	m_vkCapacity = capacityBytes;
	m_vkHead = 0;
	m_vkTail = 0;
	m_vkUsedBytes = 0;
	m_uiCurrentFrame = 0;
	m_vFrameBytesUsed.assign(framesInFlight, 0);

	VkPhysicalDeviceProperties props{};
	vkGetPhysicalDeviceProperties(physicalDevice, &props);
	m_vkImageCopyAlignment = std::max<VkDeviceSize>(16, props.limits.optimalBufferCopyOffsetAlignment);

	VkBufferCreateInfo bufferInfo{};
	bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	bufferInfo.size = m_vkCapacity;
	bufferInfo.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
	bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

	if (!VK_CHECK_BOOL(vkCreateBuffer(m_vkDevice, &bufferInfo, VK_NULL_HANDLE, &m_vkBuffer)))
	{
		syserr("StagingRingBuffer: Failed to create VkBuffer");
		return false;
	}

	VkMemoryRequirements memReqs{};
	vkGetBufferMemoryRequirements(m_vkDevice, m_vkBuffer, &memReqs);

	VkMemoryAllocateInfo allocInfo{};
	allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	allocInfo.allocationSize = memReqs.size;
	allocInfo.memoryTypeIndex = FindMemoryType(physicalDevice, memReqs.memoryTypeBits,VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

	if (allocInfo.memoryTypeIndex == UINT32_MAX)
	{
		syserr("StagingRingBuffer: Failed to find suitable host-visible memory type");
		Destroy();
		return false;
	}

	if (!VK_CHECK_BOOL(vkAllocateMemory(m_vkDevice, &allocInfo, VK_NULL_HANDLE, &m_vkMemory)))
	{
		syserr("StagingRingBuffer: Failed to allocate VkDeviceMemory");
		Destroy();
		return false;
	}

	if (!VK_CHECK_BOOL(vkBindBufferMemory(m_vkDevice, m_vkBuffer, m_vkMemory, 0)))
	{
		syserr("StagingRingBuffer: Failed to bind buffer memory");
		Destroy();
		return false;
	}

	if (!VK_CHECK_BOOL(vkMapMemory(m_vkDevice, m_vkMemory, 0, m_vkCapacity, 0, &m_pMappedData)))
	{
		syserr("StagingRingBuffer: Failed to persistently map memory");
		Destroy();
		return false;
	}

	return true;
}

/**
 * @brief Unmaps, frees, and resets all staging ring buffer state.
 */
void CVulkanStagingRingBuffer::Destroy()
{
	if (m_vkDevice != VK_NULL_HANDLE)
	{
		if (m_pMappedData != nullptr)
		{
			vkUnmapMemory(m_vkDevice, m_vkMemory);
			m_pMappedData = nullptr;
		}
		if (m_vkBuffer != VK_NULL_HANDLE)
		{
			vkDestroyBuffer(m_vkDevice, m_vkBuffer, VK_NULL_HANDLE);
			m_vkBuffer = VK_NULL_HANDLE;
		}
		if (m_vkMemory != VK_NULL_HANDLE)
		{
			vkFreeMemory(m_vkDevice, m_vkMemory, VK_NULL_HANDLE);
			m_vkMemory = VK_NULL_HANDLE;
		}
	}

	m_vkDevice = VK_NULL_HANDLE;
	m_vkCapacity = 0;
	m_vkHead = 0;
	m_vkTail = 0;
	m_vkUsedBytes = 0;
	m_vFrameBytesUsed.clear();
}

/**
 * @brief Reserves an aligned sub-region in the ring buffer.
 * @param size Requested allocation size in bytes.
 * @param alignment Required byte alignment for the returned offset.
 *
 * @return Populated SStagingAllocation with valid set on success, or zeroed struct on failure.
 */
SStagingAllocation CVulkanStagingRingBuffer::Allocate(VkDeviceSize size, VkDeviceSize alignment)
{
	SStagingAllocation alloc{};
	if (!IsInitialized() || m_pMappedData == nullptr || size == 0 || size > m_vkCapacity)
	{
		return alloc;
	}

	const VkDeviceSize effectiveAlign = std::max<VkDeviceSize>(1, alignment);
	VkDeviceSize alignedOffset = AlignUp(m_vkHead, effectiveAlign);
	VkDeviceSize padding = alignedOffset - m_vkHead;
	VkDeviceSize totalNeeded = padding + size;

	// If it doesn't fit before the end of the buffer, wrap around to offset 0
	if (alignedOffset + size > m_vkCapacity)
	{
		VkDeviceSize wrapPadding = m_vkCapacity - m_vkHead;
		alignedOffset = 0;
		totalNeeded = wrapPadding + size;
	}

	if (m_vkUsedBytes + totalNeeded > m_vkCapacity)
	{
		return alloc;
	}

	m_vkHead = (alignedOffset + size) % m_vkCapacity;
	m_vkUsedBytes += totalNeeded;
	if (!m_vFrameBytesUsed.empty())
	{
		m_vFrameBytesUsed[m_uiCurrentFrame] += totalNeeded;
	}

	alloc.buffer = m_vkBuffer;
	alloc.offset = alignedOffset;
	alloc.pMapped = static_cast<uint8_t*>(m_pMappedData) + alignedOffset;
	alloc.consumedBytes = totalNeeded;
	alloc.valid = true;

	return alloc;
}

/**
 * @brief Releases synchronous staging bytes and advances the tail.
 * @param consumedBytes Number of bytes to reclaim from the active frame accounting.
 */
void CVulkanStagingRingBuffer::ReleaseSync(VkDeviceSize consumedBytes)
{
	if (consumedBytes == 0 || m_vkCapacity == 0)
	{
		return;
	}

	const VkDeviceSize release = std::min(consumedBytes, m_vkUsedBytes);
	m_vkUsedBytes -= release;
	m_vkTail = (m_vkTail + release) % m_vkCapacity;

	if (!m_vFrameBytesUsed.empty())
	{
		m_vFrameBytesUsed[m_uiCurrentFrame] = (m_vFrameBytesUsed[m_uiCurrentFrame] >= release) ? (m_vFrameBytesUsed[m_uiCurrentFrame] - release) : 0;
	}

	if (m_vkUsedBytes == 0)
	{
		m_vkHead = 0;
		m_vkTail = 0;
	}
}

/**
 * @brief Selects the frame-in-flight slot for new allocations.
 * @param frameIndex Frame index to wrap against the tracked frame-slot count.
 */
void CVulkanStagingRingBuffer::SetActiveFrame(uint32_t frameIndex)
{
	if (m_vFrameBytesUsed.empty())
	{
		return;
	}
	m_uiCurrentFrame = frameIndex % static_cast<uint32_t>(m_vFrameBytesUsed.size());
}

/**
 * @brief Reclaims staging bytes recorded for a finished frame.
 * @param frameIndex Completed frame index whose tracked bytes should be freed.
 */
void CVulkanStagingRingBuffer::OnFrameCompleted(uint32_t frameIndex)
{
	if (m_vFrameBytesUsed.empty() || m_vkCapacity == 0)
	{
		return;
	}

	const uint32_t slot = frameIndex % static_cast<uint32_t>(m_vFrameBytesUsed.size());
	const VkDeviceSize bytesToFree = std::min(m_vFrameBytesUsed[slot], m_vkUsedBytes);
	m_vkUsedBytes -= bytesToFree;
	m_vkTail = (m_vkTail + bytesToFree) % m_vkCapacity;
	m_vFrameBytesUsed[slot] = 0;

	if (m_vkUsedBytes == 0)
	{
		m_vkHead = 0;
		m_vkTail = 0;
	}
}

/**
 * @brief Finds a Vulkan memory type matching filter and flags.
 * @param physicalDevice Physical device whose memory properties are queried.
 * @param typeFilter Bitmask of acceptable memory type indices.
 * @param properties Required VkMemoryPropertyFlags bits.
 *
 * @return Matching memory type index, or UINT32_MAX if none satisfies the request.
 */
uint32_t CVulkanStagingRingBuffer::FindMemoryType(VkPhysicalDevice physicalDevice, uint32_t typeFilter, VkMemoryPropertyFlags properties) const
{
	VkPhysicalDeviceMemoryProperties memProperties{};
	vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProperties);

	for (uint32_t i = 0; i < memProperties.memoryTypeCount; ++i)
	{
		if ((typeFilter & (1u << i)) && (memProperties.memoryTypes[i].propertyFlags & properties) == properties)
		{
			return i;
		}
	}

	return UINT32_MAX;
}

/**
 * @brief Rounds a device size up to a power-of-two alignment.
 * @param value Byte offset or size to align.
 * @param alignment Power-of-two alignment boundary.
 *
 * @return Smallest multiple of @alignment greater than or equal to @value.
 */
VkDeviceSize CVulkanStagingRingBuffer::AlignUp(VkDeviceSize value, VkDeviceSize alignment)
{
	return (value + alignment - 1) & ~(alignment - 1);
}
