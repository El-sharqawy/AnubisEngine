#pragma once

#include "TerrainMap/TerrainMap.h"
#include "Terrain/TerrainData.h"

/**
 * @brief Manages terrain-related operations and data.
 *
 * This class is responsible for initializing, managing,
 * and destroying terrain resources within the application.
 */
class CTerrainManager
{
public:
	CTerrainManager() = default;
	~CTerrainManager() = default;

	void Initialize();
	void Clear();
	void Destroy();

	// Terrain Map Accessors
public:
	/**
	 * @brief Allocates and initializes the terrain map.
	 * This function asserts that no terrain map currently exists,
	 * allocates a new CTerrainMap instance, initializes it,
	 * and assigns it to the member variable m_pTerrainMap.
	 */
	void CreateMap();

	/**
	 * @brief Allocates a new terrain map instance.
	 * This function creates a new CTerrainMap object,
	 * assigns it to the member variable m_pTerrainMap,
	 * and returns a pointer to the newly allocated map.
	 *
	 * @return Pointer to the allocated CTerrainMap instance.
	 */
	CTerrainMap* AllocateMap();

	/**
	 * @brief Retrieves a reference to the terrain map.
	 *
	 * This function asserts that the terrain map exists
	 * and returns a reference to the CTerrainMap instance.
	 *
	 * @return Reference to the CTerrainMap instance.
	 */
	CTerrainMap& GetMapRef();

	/**
	 * @brief Retrieves a constant reference to the terrain map.
	 *
	 * This function asserts that the terrain map exists
	 * and returns a constant reference to the CTerrainMap instance.
	 *
	 * @return Constant reference to the CTerrainMap instance.
	 */
	const CTerrainMap& GetMapRef() const;

	/**
	 * @brief Retrieves a pointer to the terrain map.
	 *
	 * This function asserts that the terrain map exists
	 * and returns a pointer to the CTerrainMap instance.
	 *
	 * @return Pointer to the CTerrainMap instance.
	 */
	CTerrainMap* GetMapPtr();

	/**
	 * @brief Retrieves a constant pointer to the terrain map.
	 *
	 * This function asserts that the terrain map exists
	 * and returns a constant pointer to the CTerrainMap instance.
	 *
	 * @return Constant pointer to the CTerrainMap instance.
	 */
	const CTerrainMap* GetMapPtr() const;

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
	bool LoadMap(const std::string& stMapName);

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
	bool LoadMap(const std::string& stMapName, const SVector3Df& v3PlayerPos);

	/**
	 * @brief Unloads the terrain map by name.
	 *
	 * This function checks if the provided map name matches
	 * the currently loaded map. If it does, it clears the map data.
	 *
	 * @param stMapName The name of the map to unload.
	 * @return true if the map was unloaded successfully; false otherwise.
	 */
	bool UnLoadMap(const std::string& stMapName);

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
	bool UpdateMap(const SVector3Df& v3PlayerPos);

	/**
	 * @brief Checks if the terrain map is ready.
	 *
	 * This function verifies if the terrain map has been
	 * successfully loaded and is ready for use.
	 *
	 * @return true if the map is ready; false otherwise.
	 */
	bool IsMapReady() const;

	/**
	 * @brief Renders the terrain map.
	 */
	void Render();

	// In case we will create derived classes in future
protected:
	CTerrainMap* m_pTerrainMap = nullptr;
};