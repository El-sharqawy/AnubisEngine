#include "Terrain/Terrain.h"
#include <algorithm>
#include "EngineMathVectors.h"

void CTerrain::Initialize()
{
	m_stTerrainName = "AreaTerrain";	// Terrain Name
	m_bReady = false;					// Is Terrain Ready
	m_iTerrainNum = -1;					// Terrain Number
	m_gTerrCoord.x = m_gTerrCoord.z = 0;	// Terrain Coordinates

	// Initialize Terrain Patches
	m_vecTerrainPatches.resize(PATCH_XCOUNT * PATCH_ZCOUNT);

	m_pParentMap = nullptr; // Parent Terrain Map

	m_pHeightMap = AnubisNew(CGrid<float>, MEM_TAG_TERRAIN);
}

void CTerrain::Clear()
{
	m_stTerrainName = "AreaTerrain";	// Terrain Name
	m_bReady = false;					// Is Terrain Ready
	m_iTerrainNum = -1;					// Terrain Number
	m_gTerrCoord.x = m_gTerrCoord.z = 0;	// Terrain Coordinates

	// Initialize Terrain Patches
	m_vecTerrainPatches.resize(PATCH_XCOUNT * PATCH_ZCOUNT);

	m_pParentMap = nullptr; // Parent Terrain Map
	AnubisSafeDelete(m_pHeightMap);
}

void CTerrain::GenerateTerrainPatches()
{
	for (int32_t iPatchZ = 0; iPatchZ < PATCH_ZCOUNT; iPatchZ++)
	{
		for (int32_t iPatchX = 0; iPatchX < PATCH_XCOUNT; iPatchX++)
		{
			GenerateTerrainPatches(iPatchX, iPatchZ);
		}
	}
}

void CTerrain::GenerateTerrainPatches(int32_t patchX, int32_t patchZ)
{
	const int32_t patchIndex = patchZ * PATCH_XCOUNT + patchX;
	auto& patch = m_vecTerrainPatches[patchIndex];

	if (!patch.IsUpdateNeeded()) // no update needed
	{
		return;
	}

	patch.Clear();
	patch.InitializeIndices();

	const int32_t startX = patchX * PATCH_XSIZE;
	const int32_t startZ = patchZ * PATCH_ZSIZE;

	float baseWorldX = static_cast<float>(m_gTerrCoord.x * XSIZE * CELL_SCALE) + static_cast<float>(startX * CELL_SCALE);
	float baseWorldZ = static_cast<float>(m_gTerrCoord.z * ZSIZE * CELL_SCALE) + static_cast<float>(startZ * CELL_SCALE);

	float fPatchXSizeMeters = PATCH_XSIZE * CELL_SCALE;
	float fPatchZSizeMeters = PATCH_ZSIZE * CELL_SCALE;

	auto& vertices = patch.GetVertices();
	vertices.clear();
	vertices.reserve(PATCH_VERTEX_COUNT);

	Vector3D minBounds = { baseWorldX, FLT_MAX, baseWorldZ };
	Vector3D maxBounds = { baseWorldX + static_cast<float>(PATCH_XSIZE * CELL_SCALE), FLT_MIN, baseWorldZ + static_cast<float>(PATCH_ZSIZE * CELL_SCALE) };

	for (int32_t localZ = 0; localZ <= PATCH_ZSIZE; ++localZ)
	{
		for (int32_t localX = 0; localX <= PATCH_XSIZE; ++localX)
		{
			const int32_t mapX = startX + localX;
			const int32_t mapZ = startZ + localZ;

			const float h = 0.0f;

			STerrainVertex v{};
			v.m_v3Position = Vector3D{ baseWorldX + localX * CELL_SCALE, h, baseWorldZ + localZ * CELL_SCALE };

			v.m_v2TexCoords = Vector2D{ static_cast<float>(localX) / static_cast<float>(PATCH_XSIZE), static_cast<float>(localZ) / static_cast<float>(PATCH_ZSIZE) };

			const float tileX = static_cast<float>(mapX * HEIGHT_TILE_XRATIO);
			const float tileZ = static_cast<float>(mapZ * HEIGHT_TILE_ZRATIO);

			v.m_v2WeightUV = Vector2D{ tileX / static_cast<float>(TILEMAP_XSIZE), tileZ / static_cast<float>(TILEMAP_ZSIZE) };

			auto sampleHeight = [&](int32_t x, int32_t z) -> float
				{
					x = std::clamp(x, 0, HEIGHTMAP_RAW_XSIZE - 1);
					z = std::clamp(z, 0, HEIGHTMAP_RAW_ZSIZE - 1);
					return 0.0f;
				};
			float hL = sampleHeight(mapX - 1, mapZ);
			float hR = sampleHeight(mapX + 1, mapZ);
			float hD = sampleHeight(mapX, mapZ - 1);
			float hU = sampleHeight(mapX, mapZ + 1);

			Vector3D dx(2.0f * static_cast<float>(CELL_SCALE), hR - hL, 0.0f);
			Vector3D dz(0.0f, hU - hD, 2.0f * static_cast<float>(CELL_SCALE));
			Vector3D n = EngineMath::Normalize(EngineMath::Cross(dz, dx));
			v.m_v3Normals = n;

			v.m_v4Color = Vector4D(1.0f); // default white
			vertices.push_back(v);

		}
	}

	patch.SetIsWaterPatch(false);
	patch.SetPatchIndex(patchIndex);
	patch.SetUpdateNeed(false);
}

void CTerrain::AppendTerrainRenderData(const SFrustumCulling& frustum, std::vector<SDrawIndexedIndirectCommand>& outCmds) const
{
	for (uint32_t i = 0; i < static_cast<uint32_t>(m_vecTerrainPatches.size()); ++i) 
	{
		const CTerrainPatch& patch = m_vecTerrainPatches[i];
		if (!patch.IsVisible(frustum))
		{
			continue;
		}

		// Prepare Drawing command
		DrawIndexedIndirectCommand cmd{};

		// 1. How many indices to draw
		cmd.indexCount = patch.GetIndexCount();
		cmd.instanceCount = 1;

		// Add the EBO bookmark
		cmd.firstIndex = PATCH_VERTEX_COUNT;

		// Tell the GPU where this terrain's vertices start in the VBO
		cmd.vertexOffset = static_cast<int32_t>(i * PATCH_VERTEX_COUNT);;

		cmd.firstIndex = i; // accessible as gl_BaseInstance / gl_InstanceIndex in shader if needed

		outCmds.push_back(cmd);
	}
}

