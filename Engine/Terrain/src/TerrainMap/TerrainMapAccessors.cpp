#include "Stdafx.h"
#include "TerrainMap/TerrainMap.h"
#include "Terrain/TerrainData.h"
#include "Terrain/Terrain.h"

/**
 * @brief Sets the readiness state of the terrain map.
 *
 * @param bReady True if the map is ready; false otherwise.
 */
void CTerrainMap::SetMapReady(bool bReady)
{
	m_bMapReady = bReady;
}

/**
 * @brief Checks if the terrain map is ready.
 *
 * @return True if the map is ready; false otherwise.
 */
bool CTerrainMap::IsMapReady() const
{
	return (m_bMapReady);
}

/**
 * @brief Sets the name of the terrain map.
 *
 * @param stMapName The name to set for the map.
 */
void CTerrainMap::SetMapName(const std::string& stMapName)
{
	m_strMapName = stMapName;
}

/**
 * @brief Gets the name of the terrain map.
 *
 * @return The name of the map.
 */
const std::string& CTerrainMap::GetMapName() const
{
	return (m_strMapName);
}

/**
 * @brief Gets the directory of the terrain map.
 *
 * @return The directory of the map.
 */
std::string CTerrainMap::GetMapDirectory() const
{
	return ((MAP_ASSET_PATH) + m_strMapName);
}

/**
 * @brief Sets the number of terrains in the X and Z directions.
 *
 * @param iTerrainNumX The number of terrains along the X axis.
 * @param iTerrainNumZ The number of terrains along the Z axis.
 */
void CTerrainMap::SetTerrainsCount(int32_t iTerrainNumX, int32_t iTerrainNumZ)
{
	m_iTerrainCountX = iTerrainNumX;
	m_iTerrainCountZ = iTerrainNumZ;
}

/**
 * @brief Gets the number of terrains in the X and Z directions.
 *
 * @param piTerrainNumX Output parameter for the number of terrains along the X axis.
 * @param piTerrainNumZ Output parameter for the number of terrains along the Z axis.
 */
void CTerrainMap::GetTerrainsCount(int32_t& irTerrainNumX, int32_t& irTerrainNumZ) const
{
	irTerrainNumX = m_iTerrainCountX;
	irTerrainNumZ = m_iTerrainCountZ;
}

/**
 * @brief Sets the base position of the terrain map in XZ coordinates.
 *
 * @param iBaseX The base X coordinate.
 * @param iBaseZ The base Z coordinate.
 */
void CTerrainMap::SetBasePosXZ(int32_t iBaseX, int32_t iBaseZ)
{
	m_iBasePositionX = iBaseX;
	m_iBasePositionZ = iBaseZ;
}

/**
 * @brief Gets the base position of the terrain map in XZ coordinates.
 *
 * @param piBaseX Output parameter for the base X coordinate.
 * @param piBaseZ Output parameter for the base Z coordinate.
 */
void CTerrainMap::GetBasePosXZ(int32_t& irBaseX, int32_t& irBaseZ) const
{
	// Not implemented yet
	irBaseX = m_iBasePositionX;
	irBaseZ = m_iBasePositionZ;
}

/**
 * @brief Retrieves a pointer to a terrain by its number.
 *
 * @param iTerrainNum The unique number identifier for the terrain.
 * @param ppTerrain Output parameter to receive the terrain pointer.
 * @return true if the terrain was found; false otherwise.
 */
bool CTerrainMap::GetTerrainPtr(int32_t iTerrainNum, CTerrain** ppTerrain) const
{
	if (iTerrainNum >= m_vLoadedTerrains.size())
	{
		*ppTerrain = nullptr;
		return (false);
	}

	if (m_vLoadedTerrains[iTerrainNum] == nullptr)
	{
		*ppTerrain = nullptr;
		return (false);
	}

	*ppTerrain = m_vLoadedTerrains[iTerrainNum];
	return (true);
}

/**
 * @brief Retrieves a pointer to a terrain by its number.
 *
 * @param iTerrainNum The unique number identifier for the terrain.
 * @return a pointer to a terrain by its number, null otherwise.
 */
CTerrain* CTerrainMap::GetTerrainPtr(int32_t iTerrainNum) const
{
	if (iTerrainNum >= m_vLoadedTerrains.size())
	{
		return (nullptr);
	}

	if (m_vLoadedTerrains[iTerrainNum] == nullptr)
	{
		return (nullptr);
	}

	return m_vLoadedTerrains[iTerrainNum];
}

/**
 * @brief Gets the terrain number based on world coordinates.
 *
 * @param fX The X coordinate in world space.
 * @param fZ The Z coordinate in world space.
 * @param piTerrainNum Output parameter for the terrain number.
 * @return true if the terrain number was found; false otherwise.
 */
bool CTerrainMap::GetTerrainNum(float fX, float fZ, int32_t* piTerrainNum) const
{
	float fTerrainXSize = TERRAIN_XSIZE;
	float fTerrainZSize = TERRAIN_ZSIZE;

	// Calculate terrain grid indices based on predefined terrain tile sizes
	int32_t iTerrainNumX = static_cast<int32_t>(fX / fTerrainXSize); // X-axis grid index
	int32_t iTerrainNumZ = static_cast<int32_t>(fZ / fTerrainZSize); // Z-axis grid index

	// Delegate to helper function to compute the area index
	return (GetTerrainNumByCoordinates(iTerrainNumX, iTerrainNumZ, piTerrainNum));
}

/**
 * @brief Gets the terrain number based on world coordinates.
 *
 * @param fX The X coordinate in world space.
 * @param fZ The Z coordinate in world space.
 * @return the terrain number based on world coordinates.
 */
int32_t CTerrainMap::GetTerrainNum(float fX, float fZ) const
{
	float fTerrainXSize = TERRAIN_XSIZE;
	float fTerrainZSize = TERRAIN_ZSIZE;

	// Calculate terrain grid indices based on predefined terrain tile sizes
	int32_t iTerrainNumX = static_cast<int32_t>(fX / fTerrainXSize); // X-axis grid index
	int32_t iTerrainNumZ = static_cast<int32_t>(fZ / fTerrainZSize); // Z-axis grid index

	// Delegate to helper function to compute the area index
	return (GetTerrainNumByCoordinates(iTerrainNumX, iTerrainNumZ));
}

/**
 * @brief Gets the terrain number based on terrain grid coordinates.
 *
 * @param iTerrainCoordX The X coordinate of the terrain.
 * @param iTerrainCoordZ The Z coordinate of the terrain.
 * @param piTerrainNum Output parameter for the terrain number.
 * @return true if the terrain number was found; false otherwise.
 */
bool CTerrainMap::GetTerrainNumByCoordinates(int32_t iTerrainCoordX, int32_t iTerrainCoordZ, int32_t* piTerrainNum) const
{
	if (iTerrainCoordX < 0 || iTerrainCoordZ < 0 || iTerrainCoordX >= m_iTerrainCountX || iTerrainCoordZ >= m_iTerrainCountZ)
	{
		return (false);
	}

	int32_t iTerrainIndex = iTerrainCoordZ * m_iTerrainCountX + iTerrainCoordX;

	if (iTerrainIndex >= m_vLoadedTerrains.size())
	{
		return (false);
	}

	if (!m_vLoadedTerrains[iTerrainIndex])
	{
		return (false);
	}

	if (iTerrainIndex >= 0 && iTerrainIndex < m_vLoadedTerrains.size())
	{
		*piTerrainNum = iTerrainIndex;
		return (true);
	}

	return (false);
}

/**
 * @brief Gets the terrain number based on terrain grid coordinates.
 *
 * @param iTerrainCoordX The X coordinate of the terrain.
 * @param iTerrainCoordZ The Z coordinate of the terrain.
 * @return the terrain number based on terrain grid coordinates.
 */
int32_t CTerrainMap::GetTerrainNumByCoordinates(int32_t iTerrainCoordX, int32_t iTerrainCoordZ) const
{
	if (iTerrainCoordX < 0 || iTerrainCoordZ < 0 || iTerrainCoordX >= m_iTerrainCountX || iTerrainCoordZ >= m_iTerrainCountZ)
	{
		return (-1);
	}

	int32_t iTerrainIndex = iTerrainCoordZ * m_iTerrainCountX + iTerrainCoordX;

	if (iTerrainIndex >= m_vLoadedTerrains.size())
	{
		return (-1);
	}

	if (!m_vLoadedTerrains[iTerrainIndex])
	{
		return (-1);
	}

	if (iTerrainIndex >= 0 && iTerrainIndex < m_vLoadedTerrains.size())
	{
		return (iTerrainIndex);
	}

	return (-1);
}

/**
 * @brief Gets the height of the terrain at the specified world coordinates.
 *
 * @param fX The X coordinate in world space.
 * @param fZ The Z coordinate in world space.
 * @return The height (Y coordinate) of the terrain at the specified position.
 */
float CTerrainMap::GetTerrainHeight(float fX, float fZ) const
{
	// Check if the coordinates are within the terrain map bounds
	if (fX < 0.0f || fZ < 0.0f || fX >= static_cast<float>(m_iTerrainCountX * TERRAIN_XSIZE) || fZ >= static_cast<float>(m_iTerrainCountZ * TERRAIN_ZSIZE))
	{
		return (0.0f);
	}

	// Get terrain tile size
	float fTerrainXSize = TERRAIN_XSIZE;
	float fTerrainZSize = TERRAIN_XSIZE;

	// Calculate terrain grid indices based on predefined terrain tile sizes
	int32_t iTerrainNumX = static_cast<int32_t>(fX / fTerrainXSize); // X-axis grid index
	int32_t iTerrainNumZ = static_cast<int32_t>(fZ / fTerrainZSize); // Z-axis grid index

	int32_t iTerrainNum = GetTerrainNumByCoordinates(iTerrainNumX, iTerrainNumZ);
	if (iTerrainNum == -1)
	{
		return (0.0f);
	}

	CTerrain* pTerrain = GetTerrainPtr(iTerrainNum);
	if (pTerrain == nullptr)
	{
		return (0.0f);
	}

	return (pTerrain->GetHeight(fX, fZ));
}

/**
 * @brief Gets the height of the terrain at the specified world coordinates.
 *
 * @param fX The X coordinate in world space.
 * @param fZ The Z coordinate in world space.
 * @return The height (Y coordinate) of the terrain at the specified position.
 */
float CTerrainMap::GetHeight(float fX, float fZ) const
{
	return (GetTerrainHeight(fX, fZ));
}

uint32_t CTerrainMap::GetTerrainCountX() const
{
	return (m_iTerrainCountX);
}

uint32_t CTerrainMap::GetTerrainCountZ() const
{
	return (m_iTerrainCountZ);
}

size_t CTerrainMap::GetTerrainsNum() const
{
	return (m_vLoadedTerrains.size());
}
