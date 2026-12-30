#include "TerrainMap/TerrainMap.h"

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
bool CTerrainMap::LoadMap(const SVector3Df& v3PlayerPos)
{
	// Destroy Existing Map Data
	Destroy();

	std::string strSettingsFile = GetMapDirectory() + "\\map_settings.json";

	// Load Map Settings File
	if (!LoadSettings(strSettingsFile))
	{
		syserr("Failed to Load Map Settings File {}", GetMapDirectory());
		return (false);
	}

	// Update And Create Terrain
	UpdateMap(v3PlayerPos);

	return (true);

}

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
bool CTerrainMap::LoadSettings(const std::string& stSettingsFile)
{
	// Open and read file
	std::ifstream file(stSettingsFile);
	if (!file.is_open())
	{
		syserr("Failed to open file: {}", stSettingsFile.c_str());
		return (false);
	}

	// Parse JSON
	nlohmann::json jsonData;

	try
	{
		file >> jsonData;
	}
	catch (const nlohmann::json::parse_error& e)
	{
		// logger.error("JSON parse error: {}", e.what());
		syserr("JSON parse error for File% s, error:% s", stSettingsFile.c_str(), e.what());
		return (false);
	}

	// a script type for safety?
	if (!jsonData.contains("script_type"))
	{
		// logger.error("Invalid map script type");
		syserr("JSON parse error for Map File {}, error: Failed to Load Script Type", stSettingsFile.c_str());
		return (false);
	}
	if (!jsonData.contains("map_size"))
	{
		// logger.error("Invalid map size");
		syserr("JSON parse error for Map File {}, error: Failed to Load map_size", stSettingsFile.c_str());
		return (false);
	}
	if (!jsonData.contains("base_position"))
	{
		// logger.error("Invalid map base position");
		syserr("JSON parse error for Map File {}, error: Failed to Load base_position", stSettingsFile.c_str());
		return (false);
	}
	if (!jsonData.contains("materials"))
	{
		// logger.error("Invalid map materials file format");
		syserr("JSON parse error for Map File {}, error: Failed to Load materials", stSettingsFile.c_str());
		return (false);
	}

	// TODO: Load Environment Data File (skybox, wind, weather, etc)

	const std::string& stScriptType = jsonData["script_type"].get<std::string>();
	const int32_t& iMapSizeX = jsonData["map_size"]["x"].get<int32_t>();
	const int32_t& iMapSizeZ = jsonData["map_size"]["z"].get<int32_t>();
	const int32_t& iBasePositionX = jsonData["base_position"]["x"].get<int32_t>();
	const int32_t& iBasePositionZ = jsonData["base_position"]["z"].get<int32_t>();
	const std::string& stMaterials = jsonData["materials"].get<std::string>();

	if (stScriptType != MAP_SETTINGS_SCRIPT)
	{
		syserr("Wrong Settings file ({}) Script Type: {}", stSettingsFile.c_str(), stScriptType.c_str());
		return (false);
	}

	SetTerrainsCount(iMapSizeX, iMapSizeZ);
	SetBasePosXZ(iBasePositionX, iBasePositionZ);

	std::string stMaterialsPath = stMaterials; // TODO: Resolve relative path

	return (true);
}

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
bool CTerrainMap::LoadTerrain(int32_t iTerrainCoordX, int32_t iTerrainCoordZ, int32_t iTerrainNum)
{
	if (IsTerrainLoaded(iTerrainCoordX, iTerrainCoordZ))
	{
		return (true);
	}

	const std::filesystem::path tileDir = std::filesystem::path(GetMapDirectory()) / "tiles" / ("tile_" + std::to_string(iTerrainCoordX) + "_" + std::to_string(iTerrainCoordZ));
	const std::filesystem::path filePath = tileDir / "TerrainData.json";

	// Open and read file
	std::ifstream file(filePath);
	if (!file.is_open())
	{
		syserr("Failed to open Terrain Data File file: {}", filePath.string());
		return (false);
	}

	// Parse JSON
	nlohmann::json jsonData;

	// try to parse terrain data
	try
	{
		file >> jsonData;
	}
	catch (const nlohmann::json::parse_error& e) // catch parse errors
	{
		// logger.error("JSON parse error: {}", e.what());
		syserr("Terrain: ({}, {}) JSON parse error for File {}, error: {}", iTerrainCoordX, iTerrainCoordZ, filePath.string(), e.what());
		return (false);
	}

	// a script type for safety? then that log should be deleted ...
	if (!jsonData.contains("script_type"))
	{
		// logger.error("Invalid texture file format");
		syserr("Terrain: ({}, {}) JSON parse error File {}, error: Failed to Load Script Type", iTerrainCoordX, iTerrainCoordZ, filePath.string());
		return (false);
	}

	if (!jsonData.contains("terrain_name"))
	{
		// logger.error("Invalid texture file format");
		syserr("Terrain: ({}, {}) JSON parse error File {}, error: Failed to Load Terrain Name", iTerrainCoordX, iTerrainCoordZ, filePath.string());
		return (false);
	}

	const std::string& stScriptType = jsonData["script_type"].get<std::string>();
	const std::string& stTerrainName = jsonData["terrain_name"].get<std::string>();

	if (stScriptType != TERRAIN_PROPERTIES_SCRIPT)
	{
		syserr("Terrain Data FileFormat Error");
		return (false);
	}

	CTerrain* pTerrain = AnubisNew(CTerrain, MEM_TAG_TERRAIN);

	pTerrain->Clear();
	pTerrain->Initialize();
	pTerrain->SetParentMap(this);
	pTerrain->SetTerrainCoords(iTerrainCoordX, iTerrainCoordZ);
	pTerrain->SetTerrainNumber(iTerrainNum);

	pTerrain->LoadHeightMap(GetMapName());

	pTerrain->SetName(stTerrainName);
	pTerrain->GenerateTerrainPatches();

	// Mark Terrain as Ready
	pTerrain->SetReady(true);

	// Lock the load mutex
	std::unique_lock<std::mutex> lock(m_LoadMutex);

	// Add to loaded terrains list
	m_vLoadedTerrains.push_back(pTerrain);

	return (true);
}

/**
 * @brief Checks if a terrain at the specified coordinates is already loaded.
 *
 * @param iTerrainCoordX The X coordinate of the terrain.
 * @param iTerrainCoordZ The Z coordinate of the terrain.
 * @return true if the terrain is loaded; false otherwise.
 */
bool CTerrainMap::IsTerrainLoaded(int32_t iTerrainCoordX, int32_t iTerrainCoordZ)
{
	for (size_t i = 0; i < m_vLoadedTerrains.size(); i++)
	{
		CTerrain* pTerrain = m_vLoadedTerrains[i];
		int32_t iCoordX, iCoordZ;
		pTerrain->GetTerrainCoords(iCoordX, iCoordZ);

		if (iTerrainCoordX == iCoordX && iTerrainCoordZ == iCoordZ)
		{
			return (true);
		}
	}

	return (false);
}

