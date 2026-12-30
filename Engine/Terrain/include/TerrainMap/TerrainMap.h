#pragma once

#include "Terrain/Terrain.h"
#include "TypeVector3.h"
#include <string>
#include <vector>
#include <memory>

class CTerrainMap
{
public:
	/**
	 * @brief Default Constructor.
	 */
	CTerrainMap() = default;

	/**
	 * @brief Default destructor.
	 */
	~CTerrainMap() = default;

	/**
	 * @brief Initializes the terrain map.
	 *
	 * Sets default values for terrain counts, player coordinates,
	 * loaded terrains, map name, and readiness state.
	 */
	void Initialize();

	/**
	 * @brief Clears the terrain map.
	 *
	 * Destroys all existing terrains and re-initializes the terrain map
	 * to its default state.
	 */
	void Clear();

	/**
	 * @brief Destroys the terrain map and frees resources.
	 *
	 * This function destroys all loaded terrains and calls the
	 * static destroy method of the CTerrain class to clean up
	 * terrain-related resources.
	 */
	void Destroy();

	/**
	 * @brief Destroys all loaded terrains.
	 *
	 * This function clears the list of loaded terrains and
	 * calls the static FreeAll method of the CTerrain class
	 * to free all terrain instances from the dynamic pool.
	 */
	void DestroyTerrains();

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

public:
	// Terrain Map Accessors
	/**
	 * @brief Sets the readiness state of the terrain map.
	 *
	 * @param bReady True if the map is ready; false otherwise.
	 */
	void SetMapReady(bool bReady);

	/**
	 * @brief Checks if the terrain map is ready.
	 *
	 * @return True if the map is ready; false otherwise.
	 */
	bool IsMapReady() const;

	/**
	 * @brief Sets the name of the terrain map.
	 *
	 * @param stMapName The name to set for the map.
	 */
	void SetMapName(const std::string& stMapName);

	/**
	 * @brief Gets the name of the terrain map.
	 *
	 * @return The name of the map.
	 */
	const std::string& GetMapName() const;

	/**
	 * @brief Gets the directory of the terrain map.
	 *
	 * @return The directory of the map.
	 */
	std::string GetMapDirectory() const;

	/**
	 * @brief Sets the number of terrains in the X and Z directions.
	 *
	 * @param iTerrainNumX The number of terrains along the X axis.
	 * @param iTerrainNumZ The number of terrains along the Z axis.
	 */
	void SetTerrainsCount(int32_t iTerrainNumX, int32_t iTerrainNumZ);

	/**
	 * @brief Gets the number of terrains in the X and Z directions.
	 *
	 * @param piTerrainNumX Output parameter for the number of terrains along the X axis.
	 * @param piTerrainNumZ Output parameter for the number of terrains along the Z axis.
	 */
	void GetTerrainsCount(int32_t& irTerrainNumX, int32_t& irTerrainNumZ) const;

	/**
	 * @brief Sets the base position of the terrain map in XZ coordinates.
	 *
	 * @param iBaseX The base X coordinate.
	 * @param iBaseZ The base Z coordinate.
	 */
	void SetBasePosXZ(int32_t iBaseX, int32_t iBaseZ);

	/**
	 * @brief Gets the base position of the terrain map in XZ coordinates.
	 *
	 * @param piBaseX Output parameter for the base X coordinate.
	 * @param piBaseZ Output parameter for the base Z coordinate.
	 */
	void GetBasePosXZ(int32_t& irBaseX, int32_t& irBaseZ) const;

	/**
	 * @brief Retrieves a pointer to a terrain by its number.
	 *
	 * @param iTerrainNum The unique number identifier for the terrain.
	 * @param ppTerrain Output parameter to receive the terrain pointer.
	 * @return true if the terrain was found; false otherwise.
	 */
	bool GetTerrainPtr(int32_t iTerrainNum, CTerrain** ppTerrain) const;

	/**
	 * @brief Retrieves a pointer to a terrain by its number.
	 *
	 * @param iTerrainNum The unique number identifier for the terrain.
	 * @return a pointer to a terrain by its number, null otherwise.
	 */
	CTerrain* GetTerrainPtr(int32_t iTerrainNum) const;

	/**
	 * @brief Gets the terrain number based on world coordinates.
	 *
	 * @param fX The X coordinate in world space.
	 * @param fZ The Z coordinate in world space.
	 * @param piTerrainNum Output parameter for the terrain number.
	 * @return true if the terrain number was found; false otherwise.
	 */
	bool GetTerrainNum(float fX, float fZ, int32_t* piTerrainNum) const;

	/**
	 * @brief Gets the terrain number based on world coordinates.
	 *
	 * @param fX The X coordinate in world space.
	 * @param fZ The Z coordinate in world space.
	 * @return the terrain number based on world coordinates.
	 */
	int32_t GetTerrainNum(float fX, float fZ) const;

	/**
	 * @brief Gets the terrain number based on terrain grid coordinates.
	 *
	 * @param iTerrainCoordX The X coordinate of the terrain.
	 * @param iTerrainCoordZ The Z coordinate of the terrain.
	 * @param piTerrainNum Output parameter for the terrain number.
	 * @return true if the terrain number was found; false otherwise.
	 */
	bool GetTerrainNumByCoordinates(int32_t iTerrainCoordX, int32_t iTerrainCoordZ, int32_t* piTerrainNum) const;

	/**
	 * @brief Gets the terrain number based on terrain grid coordinates.
	 *
	 * @param iTerrainCoordX The X coordinate of the terrain.
	 * @param iTerrainCoordZ The Z coordinate of the terrain.
	 * @return the terrain number based on terrain grid coordinates.
	 */
	int32_t GetTerrainNumByCoordinates(int32_t iTerrainCoordX, int32_t iTerrainCoordZ) const;

	/**
	 * @brief Gets the height of the terrain at the specified world coordinates.
	 *
	 * @param fX The X coordinate in world space.
	 * @param fZ The Z coordinate in world space.
	 * @return The height (Y coordinate) of the terrain at the specified position.
	 */
	float GetTerrainHeight(float fX, float fZ) const;

	/**
	 * @brief Gets the height of the terrain at the specified world coordinates.
	 *
	 * @param fX The X coordinate in world space.
	 * @param fZ The Z coordinate in world space.
	 * @return The height (Y coordinate) of the terrain at the specified position.
	 */
	float GetHeight(float fX, float fZ) const;

	uint32_t GetTerrainCountX() const;
	uint32_t GetTerrainCountZ() const;

	size_t GetTerrainsNum() const;

private:
	// Number of Terrains within the seamless map
	int32_t m_iTerrainCountX = 0;
	int32_t m_iTerrainCountZ = 0;

	// Base Position XZ
	int32_t m_iBasePositionX = 0;
	int32_t m_iBasePositionZ = 0;

	// Loaded Terrains
	std::vector<CTerrain*> m_vLoadedTerrains = {};

	// Player Coordinates
	SVector3Df m_v3Player = {};

	// Number of loaded terrains
	int32_t m_iNumTerrains = 0;

	// Map Name
	std::string m_strMapName = "AnubisDefaultMap";

	// Is Map Ready
	bool m_bMapReady = false;

	// Mutex for Thread-Safe Loading
	std::mutex m_LoadMutex = {};

	// Load Map Functions
public:
	/**
	 * @brief Loads the terrain map based on the player's position.
	 *
	 * This function first destroys any existing map data, then loads
	 * the map settings from a JSON file located in the map directory.
	 * If the settings are loaded successfully, it updates and creates
	 * the terrain based on the player's position.
	 *
	 * @param v3PlayerPos The current position of the player in 3D space.
	 * @return true if the map was loaded successfully; false otherwise.
	 */
	bool LoadMap(const SVector3Df& v3PlayerPos);

private:
	/**
	 * @brief Loads terrain map settings from a JSON file.
	 *
	 * This function reads the specified JSON settings file and extracts
	 * terrain map configuration data such as script type, map size,
	 * base position, and texture set. It validates the presence of
	 * required fields and sets the corresponding properties of the
	 * CTerrainMap instance.
	 *
	 * @param stSettingsFile The path to the JSON settings file.
	 * @return true if the settings were loaded successfully; false otherwise.
	 */
	bool LoadSettings(const std::string& stSettingsFile);

	/**
	 * @brief Loads a specific terrain based on its coordinates and number.
	 *
	 * This function checks if the terrain at the specified coordinates
	 * is already loaded. If not, it creates a new CTerrain instance,
	 * sets its properties, and adds it to the list of loaded terrains.
	 *
	 * @param iTerrainCoordX The X coordinate of the terrain.
	 * @param iTerrainCoordZ The Z coordinate of the terrain.
	 * @param iTerrainNum The unique number identifier for the terrain.
	 * @return true if the terrain was loaded successfully; false otherwise.
	 */
	bool LoadTerrain(int32_t iTerrainCoordX, int32_t iTerrainCoordZ, int32_t iTerrainNum = 0);

	/**
	 * @brief Checks if a terrain at the specified coordinates is already loaded.
	 *
	 * @param iTerrainCoordX The X coordinate of the terrain.
	 * @param iTerrainCoordZ The Z coordinate of the terrain.
	 * @return true if the terrain is loaded; false otherwise.
	 */
	bool IsTerrainLoaded(int32_t iTerrainCoordX, int32_t iTerrainCoordZ);
};