#include "TerrainMap/TerrainMap.h"
#include "Terrain/Terrain.h"

/**
 * @brief Initializes the terrain map.
 *
 * Sets default values for terrain counts, player coordinates,
 * loaded terrains, map name, and readiness state.
 */
void CTerrainMap::Initialize()
{
	// Number of terrains in X and Z directions
	m_iTerrainCountX = m_iTerrainCountZ = 0;

	// Base Position XZ
	m_iBasePositionX = m_iBasePositionZ = 0;

	// Number of loaded terrains
	m_iNumTerrains = 0;

	// Player Coordinates
	m_v3Player = SVector3Df(0.0f);

	// Clear loaded terrains
	m_vLoadedTerrains.clear();

	// Map Name
	m_strMapName = "AnubisDefaultMap";

	// Map not ready
	m_bMapReady = false;
}

/**
 * @brief Clears the terrain map.
 *
 * Destroys all existing terrains and re-initializes the terrain map
 * to its default state.
 */
void CTerrainMap::Clear()
{
	Destroy();
	Initialize();
}

/**
 * @brief Destroys the terrain map and frees resources.
 *
 * This function destroys all loaded terrains and calls the
 * static destroy method of the CTerrain class to clean up
 * terrain-related resources.
 */
void CTerrainMap::Destroy()
{
	DestroyTerrains();
}

/**
 * @brief Destroys all loaded terrains.
 *
 * This function clears the list of loaded terrains and
 * calls the Clear method of the CTerrain class
 * to clear all terrain instances data.
 */
void CTerrainMap::DestroyTerrains()
{
	for (CTerrain* pTerrain : m_vLoadedTerrains)
	{
		if (pTerrain)
		{
			pTerrain->Clear();
			AnubisSafeDelete(pTerrain);
		}
	}

	m_vLoadedTerrains.clear();
}

/**
 * @brief Updates the terrain map based on the player's position.
 *
 * This function iterates through the terrain grid defined by
 * m_iTerrainCountX and m_iTerrainCountZ, loading each terrain
 * sequentially and updating the count of loaded terrains.
 *
 * @param v3PlayerPos The current position of the player in 3D space.
 * @return true if the map was updated successfully; false otherwise.
 */
bool CTerrainMap::UpdateMap(const SVector3Df& v3PlayerPos)
{
	for (GLint iTerrainZ = 0; iTerrainZ < m_iTerrainCountZ; iTerrainZ++)
	{
		for (GLushort iTerrainX = 0; iTerrainX < m_iTerrainCountX; iTerrainX++)
		{
			LoadTerrain(iTerrainX, iTerrainZ, m_iNumTerrains);
			m_iNumTerrains++;
		}
	}

	return (true);
}
