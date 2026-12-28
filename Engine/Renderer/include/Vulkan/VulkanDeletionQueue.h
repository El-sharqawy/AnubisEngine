#pragma once

#include <cstdint>
#include <functional>
#include <vector>

/**
 * @brief Per-frame deferred GPU resource deletion queue.
 *
 * Queues cleanup callbacks against the frame-in-flight index that last used
 * a resource, and flushes that slot only after its frame fence has signaled.
 */
class CVulkanDeletionQueue
{
public:
	void Initialize(uint32_t framesInFlight)
	{
		m_vFrameQueues.clear();
		m_vFrameQueues.resize(framesInFlight);
	}

	void Push(uint32_t frameIndex, std::function<void()>&& fn)
	{
		if (m_vFrameQueues.empty())
		{
			fn();
			return;
		}

		const uint32_t slot = frameIndex % static_cast<uint32_t>(m_vFrameQueues.size());
		m_vFrameQueues[slot].push_back(std::move(fn));
	}

	void Flush(uint32_t frameIndex)
	{
		if (m_vFrameQueues.empty())
		{
			return;
		}

		const uint32_t slot = frameIndex % static_cast<uint32_t>(m_vFrameQueues.size());
		auto& queue = m_vFrameQueues[slot];

		// Execute in reverse order (LIFO) to respect resource creation dependencies
		for (auto it = queue.rbegin(); it != queue.rend(); ++it)
		{
			(*it)();
		}
		queue.clear();
	}

	void FlushAll()
	{
		for (uint32_t i = 0; i < static_cast<uint32_t>(m_vFrameQueues.size()); ++i)
		{
			Flush(i);
		}
	}

private:
	std::vector<std::vector<std::function<void()>>> m_vFrameQueues;
};
