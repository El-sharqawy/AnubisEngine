#pragma once

#include <atomic>
#include <mutex>
#include "Memory/MemoryTags.h"

class CGPUMemoryManager
{
	// Print Data
	bool Validate();
	void DumpLeaks();
	void PrintData();

	// Get Data
	uint64_t GetTotalAllocatedRaw() const;
	uint64_t GetTotalAllocatedUser() const;
	uint64_t GetTotalFreed() const;
	uint64_t GetPeakUsage() const;
	uint64_t GetCurrentUsage() const;
	uint64_t GetAllocationCount() const;

private:
	std::atomic<uint64_t> totalAllocatedRaw{ 0 };		// total allocated memory in bytes
	std::atomic<uint64_t> totalAllocatedUser{ 0 };		// total allocated memory in bytes
	std::atomic<uint64_t> totalFreed{ 0 };				// total freed memory in bytes
	std::atomic<uint64_t> peakUsage{ 0 };				// peak memory usage in bytes
	std::atomic<uint64_t> currentUsage{ 0 };			// current memory usage in bytes
	std::atomic<uint64_t> allocationCount{ 0 };			// number of allocations

	size_t usageByTag[MEM_TAG_COUNT]{};					// number of used bytes by each Tag

	// Use C++ standard library for cross-platform locking
	std::mutex m_lock;
};