#include "TerrainManager/TerrainManager.h"

/**
 * @brief Allocates and initializes the terrain map.
 * This function asserts that no terrain map currently exists,
 * allocates a new CTerrainMap instance, initializes it,
 * and assigns it to the member variable m_pTerrainMap.
 */
void CTerrainManager::CreateMap()
{
	assert(m_pTerrainMap == nullptr);

	if (m_pTerrainMap)
	{
		syserr("Map Already Exists!");
		Clear();
		return;
	}

	m_pTerrainMap = AllocateMap();
	m_pTerrainMap->Initialize();
	assert(m_pTerrainMap);
}

/**
 * @brief Allocates a new terrain map instance.
 * This function creates a new CTerrainMap object,
 * assigns it to the member variable m_pTerrainMap,
 * and returns a pointer to the newly allocated map.
 *
 * @return Pointer to the allocated CTerrainMap instance.
 */
CTerrainMap* CTerrainManager::AllocateMap()
{
	m_pTerrainMap = AnubisNew(CTerrainMap, MEM_TAG_TERRAIN);
	return (m_pTerrainMap);
}

/**
 * @brief Retrieves a reference to the terrain map.
 *
 * This function asserts that the terrain map exists
 * and returns a reference to the CTerrainMap instance.
 *
 * @return Reference to the CTerrainMap instance.
 */
CTerrainMap& CTerrainManager::GetMapRef()
{
	assert(m_pTerrainMap);
	return (*m_pTerrainMap);
}

/**
 * @brief Retrieves a constant reference to the terrain map.
 *
 * This function asserts that the terrain map exists
 * and returns a constant reference to the CTerrainMap instance.
 *
 * @return Constant reference to the CTerrainMap instance.
 */
const CTerrainMap& CTerrainManager::GetMapRef() const
{
	assert(m_pTerrainMap);
	return (*m_pTerrainMap);
}

/**
 * @brief Retrieves a pointer to the terrain map.
 *
 * This function asserts that the terrain map exists
 * and returns a pointer to the CTerrainMap instance.
 *
 * @return Pointer to the CTerrainMap instance.
 */
CTerrainMap* CTerrainManager::GetMapPtr()
{
	return (m_pTerrainMap);
}

/**
 * @brief Retrieves a constant pointer to the terrain map.
 *
 * This function asserts that the terrain map exists
 * and returns a constant pointer to the CTerrainMap instance.
 *
 * @return Constant pointer to the CTerrainMap instance.
 */
const CTerrainMap* CTerrainManager::GetMapPtr() const
{
	return (m_pTerrainMap);
}

/**
 * @brief Loads the terrain map by name.
 *
 * This function clears any existing map data, sets the map name,
 * and attempts to load the map. If successful, it marks the map
 * as ready.
 *
 * @param stMapName The name of the map to load.
 * @return true if the map was loaded successfully; false otherwise.
 */
bool CTerrainManager::LoadMap(const std::string& stMapName)
{
	if (!m_pTerrainMap)
	{
		syserr("No Map Allocated!");
		return (false);
	}
	// Reset Renderer Vault for New Map Loading
	m_pTerrainMap->Clear();
	m_pTerrainMap->SetMapReady(false);
	m_pTerrainMap->SetMapName(stMapName);

	if (!m_pTerrainMap->LoadMap(0.0f))
	{
		syserr("Failed to Load The Map %s", stMapName.c_str());
		return (false);
	}

	m_pTerrainMap->SetMapReady(true);
	return (true);
}

/**
 * @brief Loads the terrain map by name and player position.
 *
 * This function clears any existing map data, sets the map name,
 * and attempts to load the map using the provided player position.
 * If successful, it marks the map as ready.
 *
 * @param stMapName The name of the map to load.
 * @param v3PlayerPos The current position of the player in 3D space.
 * @return true if the map was loaded successfully; false otherwise.
 */
bool CTerrainManager::LoadMap(const std::string& stMapName, const SVector3Df& v3PlayerPos)
{
	if (!m_pTerrainMap)
	{
		syserr("No Map Allocated!");
		return (false);
	}

	m_pTerrainMap->Clear();
	m_pTerrainMap->SetMapReady(false);
	m_pTerrainMap->SetMapName(stMapName);

	if (!m_pTerrainMap->LoadMap(v3PlayerPos))
	{
		syserr("Failed to Load The Map {}", stMapName.c_str());
		return (false);
	}

	m_pTerrainMap->SetMapReady(true);
	return (true);
}

/**
 * @brief Unloads the terrain map by name.
 *
 * This function checks if the provided map name matches
 * the currently loaded map. If it does, it clears the map data.
 *
 * @param stMapName The name of the map to unload.
 * @return true if the map was unloaded successfully; false otherwise.
 */
bool CTerrainManager::UnLoadMap(const std::string& stMapName)
{
	const CTerrainMap& rTerrainMap = GetMapRef();
	if (stMapName != rTerrainMap.GetMapName() && "" != rTerrainMap.GetMapName())
	{
		syserr("Unload Map {} Failed", stMapName);
		return false;
	}

	Clear();
	return (true);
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
bool CTerrainManager::UpdateMap(const SVector3Df& v3PlayerPos)
{
	if (!m_pTerrainMap)
	{
		return (false);
	}

	CTerrainMap& rMap = GetMapRef();
	rMap.UpdateMap(v3PlayerPos);
	return (true);
}

/**
 * @brief Checks if the terrain map is ready.
 *
 * This function verifies if the terrain map has been
 * successfully loaded and is ready for use.
 *
 * @return true if the map is ready; false otherwise.
 */
bool CTerrainManager::IsMapReady() const
{
	if (!m_pTerrainMap)
	{
		return (false);
	}

	return (m_pTerrainMap->IsMapReady());
}

/**
 * @brief Renders the terrain map.
 */
void CTerrainManager::Render()
{
	if (!m_pTerrainMap)
	{
		return;
	}

	// m_pTerrainMap->RenderMap();
}
