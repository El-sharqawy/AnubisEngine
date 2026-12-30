#include "Terrain/Terrain.h"
#include "TerrainMap/TerrainMap.h"
#include "Logging/LogManager.h"

const std::string& CTerrain::GetName() const
{
	return (m_stTerrainName);
}

void CTerrain::SetName(const std::string& stName)
{
	m_stTerrainName = stName;
}

bool CTerrain::IsReady() const
{
	return m_bReady;
}

void CTerrain::SetReady(bool bReady)
{
	m_bReady = bReady;
}

int32_t CTerrain::GetTerrainNumber() const
{
	return m_iTerrainNum;
}

void CTerrain::SetTerrainNumber(int32_t iTerrainNum)
{
	m_iTerrainNum = iTerrainNum;
}

void CTerrain::GetTerrainCoords(int32_t& irX, int32_t& irZ) const
{
	irX = m_gTerrCoord.x;
	irZ = m_gTerrCoord.z;
}

STerrainCoord CTerrain::GetTerrainCoords() const
{
	return (m_gTerrCoord);
}

void CTerrain::SetTerrainCoords(int32_t iX, int32_t iZ)
{
	m_gTerrCoord.x = iX;
	m_gTerrCoord.z = iZ;
}

int32_t CTerrain::GetTerrainXCoord() const
{
	return (m_gTerrCoord.x);
}

int32_t CTerrain::GetTerrainZCoord() const
{
	return (m_gTerrCoord.z);
}

void CTerrain::SetTerrainXCoord(int32_t iX)
{
	m_gTerrCoord.x = iX;
}

void CTerrain::SetTerrainZCoord(int32_t iZ)
{
	m_gTerrCoord.z = iZ;
}

CTerrainMap* CTerrain::GetParentMap() const
{
	return m_pParentMap;
}

void CTerrain::SetParentMap(CTerrainMap* pMap)
{
	m_pParentMap = pMap;
}

std::vector<CTerrainPatch>& CTerrain::GetPatches()
{
	return m_vecTerrainPatches;
}

const std::vector<CTerrainPatch>& CTerrain::GetPatches() const
{
	return m_vecTerrainPatches;
}

CGrid<float>* CTerrain::GetHeightMap()
{
	return m_pHeightMap;
}

const CGrid<float>* CTerrain::GetHeightMap() const
{
	return m_pHeightMap;
}

float CTerrain::GetHeightMap(int32_t iX, int32_t iZ)
{
	if (!m_pHeightMap || !m_pHeightMap->IsInitialized())
	{
		syserr("CTerrain::GetHeightMap: HeightMap Is not Initialized");
		return (0.0f);
	}

	if (iX > HEIGHTMAP_RAW_XSIZE || iZ > HEIGHTMAP_RAW_ZSIZE || iX < 0 || iZ < 0)
	{
		return (0.0f);
	}

	return (m_pHeightMap->Get(iX, iZ));
}

float CTerrain::GetHeightMap(float fX, float fZ)
{
	if (!m_pHeightMap || !m_pHeightMap->IsInitialized())
	{
		syserr("CTerrain::GetHeightMap: HeightMap Is not Initialized");
		return (0.0f);
	}

	// Adding 0.5 then casting is the same as rounding
	// 0.3 + 0.5 = 0.8 -> cast to 0
	// 0.7 + 0.5 = 1.2 -> cast to 1

	int32_t iX = static_cast<int32_t>(fX);
	int32_t iZ = static_cast<int32_t>(fZ);

	if (iX > HEIGHTMAP_RAW_XSIZE || iZ > HEIGHTMAP_RAW_ZSIZE || iX < 0 || iZ < 0)
	{
		return (0.0f);
	}

	return (m_pHeightMap->Get(iX, iZ));
}

/*----------------------------------------------------------
* Calculates interpolated height at precise world coordinates (x,y)
*
* Parameters:
*   x, z - World coordinates in the same units as terrain positioning
*
* Key Concepts:
* - Terrain is divided into tiles with heightmap cells (CELLSCALE units per cell edge)
* - Uses bilinear interpolation between 4 heightmap points
* - Returns 0.0f if coordinates are outside this terrain tile
* - Height values are scaled by m_fHeightScale (terrain vertical scale)
*
* Coordinate Transformation:
* World Coordinates -> Terrain Tile Local -> Heightmap Cell -> Triangle Interpolation
*
* Visualization of heightmap cell interpolation:
*       (x,y)
*        /|
*       / |    When in left triangle (xdist <= ydist)
*      /--|
*     /___|
*
*     |\
*     | \     When in right triangle (xdist > ydist)
*     |--\
*     |___\
*
* @param fX World X coordinate
* @param fZ World Z coordinate
*----------------------------------------------------------*/
float CTerrain::GetHeight(float fX, float fZ)
{
	int32_t iX = static_cast<int32_t>(fX + 0.5f);
	int32_t iZ = static_cast<int32_t>(fZ + 0.5f);

	// 1. Convert world coordinates to this tile's local space
	iX -= m_gTerrCoord.x - TERRAIN_XSIZE;
	iZ -= m_gTerrCoord.z - TERRAIN_ZSIZE;

	// 2. Skip if outside tile boundaries
	if (iX > TERRAIN_XSIZE || iZ > TERRAIN_ZSIZE || iX < 0 || iZ < 0)
	{
		return (0.0f);
	}

	// 3. Position within current cell (0 to CELL_SCALE_METER-1)
	float fLocalX = static_cast<float>(iX % CELL_SCALE_METER);	// Horizontal offset in cell
	float fLocalZ = static_cast<float>(iZ % CELL_SCALE_METER);	// Vertical offset in cell

	// 4. Convert to heightmap grid coordinates
	const float fInvCellScale = 1.0f / static_cast<float>(CELL_SCALE_METER);
	int32_t iGridX = iX / CELL_SCALE_METER;	// Integer grid X
	int32_t iGridZ = iZ / CELL_SCALE_METER;	// Integer grid Z

	// 5. Get base height (top-left corner)
	float hTL = GetHeightMap(iGridX, iGridZ);

	// 6. Get opposite corner height (bottom-right)
	float hBR = GetHeightMap(iGridX + 1, iGridZ + 1);

	// 7. Determine which triangle contains the point
	if (fLocalX <= fLocalZ)
	{
		// 7a. Get bottom-left height
		float hBL = GetHeightMap(iGridX, iGridZ + 1);

		// 7b. Calculate slopes between vertices
		float slopeX = (hBR - hBL) * fInvCellScale; // Slope along X
		float slopeZ = (hBL - hTL) * fInvCellScale; // Slope along Z

		// 7c. Interpolate height within left triangle
		return (hTL + slopeX * fLocalX + slopeZ * fLocalZ);
	}
	else	// Lower-right triangle (TL-TR-BR)
	{
		// 8a. Get top-right height
		float hTR = GetHeightMap(iGridX + 1, iGridZ);

		// 8b. Calculate slopes between vertices
		float slopeX = (hTR - hTL) * fInvCellScale;  // Left-to-right slope
		float slopeZ = (hBR - hTR) * fInvCellScale;  // Top-to-bottom slope

		// 8c. Interpolate height using position weights
		return hTL + (fLocalX * slopeX) + (fLocalZ * slopeZ);
	}

	// Should never reach here
	return (0.0f);
}

float CTerrain::SampleHeightGlobal(float fX, float fZ)
{
	const float fHeightMapXSize = HEIGHTMAP_RAW_XSIZE;
	const float fHeightMapZSize = HEIGHTMAP_RAW_ZSIZE;
	const float fXSize = XSIZE;
	const float fZSize = ZSIZE;

	// If inside current terrain, return directly
	if (fX >= 0 && fZ >= 0 && fX < fHeightMapXSize && fZ < fHeightMapZSize)
	{
		return GetHeightMap(fX, fZ);
	}

	// Determine which neighbor terrain (if any) this coordinate belongs to
	int32_t neighborCoordX = m_gTerrCoord.x;
	int32_t neighborCoordZ = m_gTerrCoord.z;
	float localX = fX;
	float localZ = fZ;

	if (fX < 0)
	{
		neighborCoordX -= 1;
		localX += fXSize;
	}
	else if (fX > fHeightMapXSize)
	{
		neighborCoordX += 1;
		localX -= fXSize;
	}

	if (fZ < 0)
	{
		neighborCoordZ -= 1;
		localZ += fZSize;
	}
	else if (fZ > fHeightMapZSize)
	{
		neighborCoordZ += 1;
		localZ -= fZSize;
	}

	// Try to get the neighbor terrain number
	int32_t neighborTerrainNum = GetParentMap()->GetTerrainNumByCoordinates(neighborCoordX, neighborCoordZ);
	if (neighborTerrainNum == -1)
	{
		// Fallback: clamp to edge of current terrain
		return GetHeightMap(
			std::clamp(fX, 0.0f, fHeightMapXSize - 1),
			std::clamp(fZ, 0.0f, fHeightMapZSize - 1)
		);
	}

	CTerrain* pNeighbor = GetParentMap()->GetTerrainPtr(neighborTerrainNum);
	if (pNeighbor == nullptr)
	{
		// Fallback: clamp to edge of current terrain
		return GetHeightMap(
			std::clamp(fX, 0.0f, fHeightMapXSize - 1),
			std::clamp(fZ, 0.0f, fHeightMapZSize - 1)
		);
	}

	return pNeighbor->GetHeightMap(localX, localZ);
}
