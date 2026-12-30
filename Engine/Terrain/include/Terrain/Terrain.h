#pragma once

#include "TerrainPatch.h"
#include "API/CommandList.h"

class CTerrainMap;

class CTerrain
{
public:
	CTerrain() = default;
	~CTerrain() = default;

	void Initialize();
	void Clear();

	void GenerateTerrainPatches();
	void GenerateTerrainPatches(int32_t iPatchNumX, int32_t iPatchNumZ);
	void AppendTerrainRenderData(const SFrustumCulling& frustum, std::vector<DrawIndexedIndirectCommand>& outCmds) const;

	// Terrain Accessors
public:
	const std::string& GetName() const;
	void SetName(const std::string& stName);

	bool IsReady() const;
	void SetReady(bool bReady);

	int32_t GetTerrainNumber() const;
	void SetTerrainNumber(int32_t iTerrainNum);

	void GetTerrainCoords(int32_t& irX, int32_t& irZ) const;
	STerrainCoord GetTerrainCoords() const;

	void SetTerrainCoords(int32_t iX, int32_t iZ);

	int32_t GetTerrainXCoord() const;
	int32_t GetTerrainZCoord() const;
	void SetTerrainXCoord(int32_t iX);
	void SetTerrainZCoord(int32_t iZ);

	CTerrainMap* GetParentMap() const;
	void SetParentMap(CTerrainMap* pMap);

	std::vector<CTerrainPatch>& GetPatches();
	const std::vector<CTerrainPatch>& GetPatches() const;

	CGrid<float>* GetHeightMap();
	const CGrid<float>* GetHeightMap() const;

private:
	// Terrain Patches
	std::vector<CTerrainPatch> m_vecTerrainPatches;

	// Terrain Name
	std::string m_stTerrainName = "AreaTerrain";

	// Is Terrain Ready
	bool m_bReady = false;

	// Terrain Number
	int32_t m_iTerrainNum = 0;

	// Terrain Coordinates
	STerrainCoord m_gTerrCoord = {};

	// Parent Terrain Map
	CTerrainMap* m_pParentMap = nullptr;
	CGrid<float>* m_pHeightMap = nullptr; // Heightmap Grid

	// Terrain Load
public:
	// Terrain Properties File
	bool NewTerrainProperties(const std::string& stMapName) const;
	bool SaveTerrainProperties(const std::string& stMapName) const;

	// Terrain Heightmap Functions
	bool LoadHeightMap(const std::string& stHeightMapFile);
	bool NewHeightMap(const std::string& stMapName) const;
	bool SaveHeightMap(const std::string& stMapName);

	float GetHeightMap(int32_t iX, int32_t iZ);
	float GetHeightMap(float fX, float fZ);
	float GetHeight(float fX, float fZ);
	float SampleHeightGlobal(float fX, float fZ);

};