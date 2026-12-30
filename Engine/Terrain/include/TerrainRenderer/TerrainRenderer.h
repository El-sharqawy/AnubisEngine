#pragma once

#include "API/CommandList.h"
#include "API/Buffer.h"
#include "TypeVector3.h"
#include "TypeVector4.h"

class CTerrain;

struct STerrainLayerGPUData
{
	int32_t slices[4] = { 0, 0, 0, 0 };
	Vector4D uvScale = { 8.f, 8.f, 8.f, 8.f };
	Vector4D normalStrength = { 1.f, 1.f, 1.f, 1.f };
	Vector4D roughnessMul = { 1.f, 1.f, 1.f, 1.f };
	Vector4D triplanar = { 0.f, 0.f, 0.f, 0.f };
	Vector3D tint[4] =
	{
		Vector3D(1,1,1), Vector3D(1,1,1),
		Vector3D(1,1,1), Vector3D(1,1,1)
	};
};

class CTerrainRenderer
{
public:
	CTerrainRenderer() = default;
	~CTerrainRenderer() = default;

	bool Initialize(int32_t terrainsX, int32_t terrainsZ, uint32_t vertices, uint32_t indices);
	bool InitializeTerrainBuffers(int32_t terrainsX, int32_t terrainsZ, uint32_t vertices, uint32_t indices);

	void Destroy();
	void DestroyTerrainBuffers();

	void SetIsInitialized(bool bIsInitialized);
	bool IsInitialized() const;

private:
	// Terrain Dynamic Batch (VAO)
	IBuffer* m_pTerrainIndirectBufferObject = nullptr;

	// Indirect Commands Cache
	std::vector<DrawIndexedIndirectCommand> m_vIndirectTerrainCommands;

	bool m_bIsInitialized = false;
};