#include "Terrain/Terrain.h"
#include "Logging/LogManager.h"
#include <nlohmann/json.hpp>

bool CTerrain::NewTerrainProperties(const std::string& stMapName) const
{
	const std::filesystem::path tileDir = std::filesystem::path(stMapName) / "tiles" / ("tile_" + std::to_string(m_gTerrCoord.x) + "_" + std::to_string(m_gTerrCoord.z));
	const std::filesystem::path filePath = tileDir / "TerrainData.json";

	nlohmann::json jsonMapData;
	jsonMapData["script_type"] = TERRAIN_PROPERTIES_SCRIPT;
	jsonMapData["terrain_name"] = m_stTerrainName;
	jsonMapData["coord_x"] = m_gTerrCoord.x;
	jsonMapData["coord_z"] = m_gTerrCoord.z;

	try
	{
		std::filesystem::create_directories(tileDir);

		std::ofstream file(filePath);
		file.exceptions(std::ofstream::failbit | std::ofstream::badbit);
		file << std::setw(2) << jsonMapData << '\n';

		syslog("Successfully created area property file ({})", filePath.string());
	}
	catch (const std::exception& e)
	{
		syserr("Failed to create the file {}, error: {}", filePath.string(), e.what());
		return false;
	}

	return (true);
}

bool CTerrain::SaveTerrainProperties(const std::string& stMapName) const
{
	const std::filesystem::path tileDir = std::filesystem::path(stMapName) / "tiles" / ("tile_" + std::to_string(m_gTerrCoord.x) + "_" + std::to_string(m_gTerrCoord.z));
	const std::filesystem::path filePath = tileDir / "TerrainData.json";

	nlohmann::json jsonMapData;
	jsonMapData["script_type"] = TERRAIN_PROPERTIES_SCRIPT;
	jsonMapData["terrain_name"] = m_stTerrainName;
	jsonMapData["coord_x"] = m_gTerrCoord.x;
	jsonMapData["coord_z"] = m_gTerrCoord.z;

	try
	{
		std::filesystem::create_directories(tileDir);

		std::ofstream file(filePath);
		file.exceptions(std::ofstream::failbit | std::ofstream::badbit);
		file << std::setw(2) << jsonMapData << '\n';

		syslog("Successfully created area property file ({})", filePath.string());
	}
	catch (const std::exception& e)
	{
		syserr("Failed to create the file {}, error: {}", filePath.string(), e.what());
		return false;
	}

	return (true);
}

bool CTerrain::LoadHeightMap(const std::string& stMapName)
{
	const std::filesystem::path tileDir = std::filesystem::path(stMapName) / "tiles" / ("tile_" + std::to_string(m_gTerrCoord.x) + "_" + std::to_string(m_gTerrCoord.z));
	const std::filesystem::path filePath = tileDir / "heightmap.raw";

	if (!m_pHeightMap->LoadFromFile(filePath.string()))
	{
		syserr("Failed to Initialize Heightmap for Terrain ({}, {})", m_gTerrCoord.x, m_gTerrCoord.z);
		return (false);
	}

	syslog("Loaded Height map {}", filePath.string());
	return (true);
}

bool CTerrain::NewHeightMap(const std::string& stMapName) const
{
	const std::filesystem::path tileDir = std::filesystem::path(stMapName) / "tiles" / ("tile_" + std::to_string(m_gTerrCoord.x) + "_" + std::to_string(m_gTerrCoord.z));
	const std::filesystem::path filePath = tileDir / "heightmap.raw";

	std::filesystem::create_directories(tileDir);

	CGrid<float> rHeightMap = CGrid<float>(HEIGHTMAP_RAW_XSIZE, HEIGHTMAP_RAW_ZSIZE, 0.0f);
	if (!rHeightMap.SaveToFile(filePath.string()))
	{
		syserr("Failed to create new heightmap file {}", filePath.string());
		return false;
	}

	return (true);
}

bool CTerrain::SaveHeightMap(const std::string& stMapName)
{
	const std::filesystem::path tileDir = std::filesystem::path(stMapName) / "tiles" / ("tile_" + std::to_string(m_gTerrCoord.x) + "_" + std::to_string(m_gTerrCoord.z));
	const std::filesystem::path filePath = tileDir / "heightmap.raw";

	if (!m_pHeightMap->SaveToFile(filePath.string()))
	{
		syserr("Failed to save heightmap file {}", filePath.string());
		return (false);
	}

	return (true);
}

