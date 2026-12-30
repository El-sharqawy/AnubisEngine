#include "TerrainManager/TerrainManager.h"

/**
 * @brief Initializes the terrain manager.
 */
void CTerrainManager::Initialize()
{
	Clear();
}

/**
 * @brief Clears the terrain manager.
 */
void CTerrainManager::Clear()
{
	if (m_pTerrainMap)
	{
		m_pTerrainMap->Clear();
	}
}

/**
 * @brief Destroys the terrain manager and frees resources.
 */
void CTerrainManager::Destroy()
{
	if (m_pTerrainMap)
	{
		m_pTerrainMap->Destroy();
		AnubisSafeDelete(m_pTerrainMap);
	}
}

