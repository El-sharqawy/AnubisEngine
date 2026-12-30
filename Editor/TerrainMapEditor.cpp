#include "Stdafx.h"
#include "TerrainMapEditor.h"
#include "Core/include/Logging/LogManager.h"
#include "Math/include/EngineMath.h"
#include "Terrain/include/Terrain/Terrain.h"

void CTerrainMapEditor::SetTerrainMap(CTerrainMap* pTerrainMap)
{
	m_pTerrainMap = pTerrainMap;
}

CTerrainMap* CTerrainMapEditor::GetTerrainMap()
{
	return (m_pTerrainMap);
}

/**
 * @brief Sets the number of terrains in the X and Z directions.
 *
 * @param iTerrainNumX The number of terrains along the X axis.
 * @param iTerrainNumZ The number of terrains along the Z axis.
 */
void CTerrainMapEditor::SetTerrainsCount(int32_t iTerrainNumX, int32_t iTerrainNumZ)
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
void CTerrainMapEditor::GetTerrainsCount(int32_t& irTerrainNumX, int32_t& irTerrainNumZ) const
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
void CTerrainMapEditor::SetBasePosXZ(int32_t iBaseX, int32_t iBaseZ)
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
void CTerrainMapEditor::GetBasePosXZ(int32_t& irBaseX, int32_t& irBaseZ) const
{
	// Not implemented yet
	irBaseX = m_iBasePositionX;
	irBaseZ = m_iBasePositionZ;
}

void CTerrainMapEditor::SetMapName(const std::string& stMapName)
{
	m_strMapName = stMapName;
}

/**
 * @brief Creates a default materials file for the terrain map.
 *
 * This function checks if a materials file already exists in the
 * specified map directory. If not, it creates a new materials
 * file with default values.
 *
 * @param stMapName The name of the map directory.
 * @return true if the materials file was created successfully or
 *         already exists; false otherwise.
 */
bool CTerrainMapEditor::CreateMaterialsFile(const std::string& stMapName)
{
	std::string stMaterialsFile = MAP_ASSET_PATH + stMapName + "\\materials.json";

	std::ifstream file(stMaterialsFile);
	if (file.good())
	{
		file.close();
		return (true);
	}

	nlohmann::json jsonData;

	jsonData["materials_count"] = 0;
	jsonData["materials"] = nlohmann::json::array(); // Empty array

	// Save Map Materials File
	try
	{
		std::ofstream file(stMaterialsFile);
		file.exceptions(std::ofstream::failbit | std::ofstream::badbit); // <-- this is critical

		file << std::setw(4) << jsonData << std::endl;
		file.close();

		syslog("successfully created map materials file ({})", stMaterialsFile.c_str());
	}
	catch (const std::exception& e)
	{
		syserr("Failed to Save the file {}, error: {}", stMaterialsFile.c_str(), e.what());
		return (false);
	}

	return (true);
}

/**
 * @brief Creates terrain files for the specified terrain coordinates.
 *
 * This function creates the necessary directory structure for the
 * terrain at the given coordinates and initializes its properties
 * by creating a new CTerrain instance and calling its
 * NewTerrainProperties method.
 *
 * @param iTerrCoordX The X coordinate of the terrain.
 * @param iTerrCoordZ The Z coordinate of the terrain.
 * @return true if the terrain files were created successfully; false otherwise.
 */
bool CTerrainMapEditor::CreateTerrainFiles(int32_t iTerrCoordX, int32_t iTerrCoordZ)
{
	CTerrain* pTerrainMap = AnubisNew(CTerrain, MEM_TAG_TERRAIN);
	pTerrainMap->SetTerrainCoords(iTerrCoordX, iTerrCoordZ);

	const std::filesystem::path tileDir = std::filesystem::path(GetMapDirectory()) / "tiles" / ("tile_" + std::to_string(iTerrCoordX) + "_" + std::to_string(iTerrCoordZ));
	const std::filesystem::path filePath = tileDir / "TerrainData.json";

	if (!std::filesystem::exists(tileDir))
	{
		std::filesystem::create_directories(tileDir);  // Creates parent directories too
	}

	// Create Terrain Properties (Objects, objs Pos, etc)
	if (!pTerrainMap->NewTerrainProperties(GetMapDirectory()))
	{
		syserr("Failed to Create Property File for Map: {} with coords({}, {})", GetMapName(), iTerrCoordX, iTerrCoordZ);
		AnubisSafeDelete(pTerrainMap);
		return (false);
	}

	// Create Height Map File
	if (!pTerrainMap->NewHeightMap(GetMapDirectory()))
	{
		syserr("Failed to Create Heightmap File for Map: {} with coords({}, {})", GetMapName(), iTerrCoordX, iTerrCoordZ);
		AnubisSafeDelete(pTerrainMap);
		return (false);
	}

	/*
	// Create Mateirals Map Files
	if (!pTerrainMap->NewMaterialsWeightMap(GetMapDirectory()))
	{
		syserr("Failed to Create Weight Map File for Map: {} with coords({}, {})", GetMapName(), iTerrCoordX, iTerrCoordZ);
		AnubisSafeDelete(pTerrainMap);
		return (false);
	}

	if (!pTerrainMap->NewWaterMap(GetMapDirectory()))
	{
		syserr("Failed to Create Water Map File for Map: {} with coords({}, {})", GetMapName(), iTerrCoordX, iTerrCoordZ);
		AnubisSafeDelete(pTerrainMap);
		return (false);
	}

	if (!pTerrainMap->NewAttrMap(GetMapDirectory()))
	{
		syserr("Failed to Create Attribute Map File for Map: {} with coords({}, {})", GetMapName(), iTerrCoordX, iTerrCoordZ);
		AnubisSafeDelete(pTerrainMap);
		return (false);
	}
	*/

	AnubisSafeDelete(pTerrainMap);
	return (true);
}

/**
 * @brief Saves the terrain map settings to a JSON file.
 *
 * This function creates a JSON representation of the terrain map
 * settings, including map size, base position, and texture set,
 * and saves it to a file in the specified map directory.
 *
 * @param stMapName The name of the map directory.
 * @return true if the settings file was saved successfully; false otherwise.
 */
bool CTerrainMapEditor::SaveSettingsFile(const std::string& stMapName)
{
#if defined(_WIN32) || defined(_WIN64)
	std::string stMapDataFileName = stMapName + "\\map_settings.json";
#else
	std::string stMapDataFileName = stMapName + "/map_settings.json";
#endif

	nlohmann::json jsonMapData;

	jsonMapData["script_type"] = MAP_SETTINGS_SCRIPT;

	int32_t iTerrainCountX, iTerrainCountZ;
	if (m_pTerrainMap)
	{
		m_pTerrainMap->GetTerrainsCount(iTerrainCountX, iTerrainCountZ);
	}
	else
	{
		GetTerrainsCount(iTerrainCountX, iTerrainCountZ);
	}

	if (iTerrainCountX != 0 && iTerrainCountZ != 0)
	{
		jsonMapData["map_size"]["x"] = iTerrainCountX;
		jsonMapData["map_size"]["z"] = iTerrainCountZ;
	}
	else
	{
		jsonMapData["map_size"]["x"] = 1;
		jsonMapData["map_size"]["z"] = 1;
	}

	int32_t iBaseBosX = 0, iBaseBosZ = 0;
	if (m_pTerrainMap)
	{
		m_pTerrainMap->GetBasePosXZ(iBaseBosX, iBaseBosZ);
	}


	jsonMapData["base_position"]["x"] = iBaseBosX; // m_iBasePositionX
	jsonMapData["base_position"]["z"] = iBaseBosZ; // m_iBasePositionZ

#if defined(_WIN32) || defined(_WIN64)
	jsonMapData["materials"] = GetMapDirectory() + "\\materials.json";
#else
	jsonMapData["materials"] = GetMapDirectory() + "/materials.json";
#endif

	// Save Map Settings File
	try
	{
		std::ofstream file(stMapDataFileName);
		file.exceptions(std::ofstream::failbit | std::ofstream::badbit); // <-- this is critical

		file << std::setw(4) << jsonMapData << std::endl;
		file.close();

		syslog("Successfully saved map settings file ({})", stMapDataFileName.c_str());
	}
	catch (const std::exception& e)
	{
		syserr("Failed to Save the file {}, error: {}", stMapDataFileName.c_str(), e.what());
		return (false);
	}

	// Save Materials File
	return (true);
}

/**
 * @brief Saves all loaded terrains in the terrain map.
 *
 * This function iterates through all loaded terrains and calls
 * their SaveTerrainProperties method to save their individual
 * properties to files in the specified map directory.
 *
 * @return true if all terrains were saved successfully; false otherwise.
 */
bool CTerrainMapEditor::SaveTerrains()
{
	for (GLbyte i = 0; i < m_pTerrainMap->GetTerrainsNum(); i++)
	{
		CTerrain* pTerrain = nullptr;
		if (!m_pTerrainMap->GetTerrainPtr(i, &pTerrain))
		{
			continue;
		}

		int32_t iCoordX, iCoordZ;
		pTerrain->GetTerrainCoords(iCoordX, iCoordZ);

		// Save Property of the terrain
		if (!pTerrain->SaveTerrainProperties(GetMapDirectory()))
		{
			syserr("Failed to Save Terrain Property File");
			return (false);
		}

		// Save Height Map ... etc
		if (!pTerrain->SaveHeightMap(GetMapDirectory()))
		{
			syserr("Failed to Save Terrain Heightmap File");
			return (false);
		}

		/*
		if (!pTerrain->SaveMaterialsWeightMap(GetMapDirectory()))
		{
			syserr("Failed to Save Terrain Materials map File");
			return (false);
		}

		if (!pTerrain->SaveWaterMap(GetMapDirectory()))
		{
			syserr("Failed to Save Terrain Water map File");
			return (false);
		}

		if (!pTerrain->SaveAttrMap(GetMapDirectory()))
		{
			syserr("Failed to Save Terrain Attribute map File");
			return (false);
		}*/

	}

	return (true);
}

std::string CTerrainMapEditor::GetMapName() const
{
	return m_pTerrainMap ? m_pTerrainMap->GetMapName() : std::string{};
}

std::string CTerrainMapEditor::GetMapDirectory() const
{
	return m_pTerrainMap ? m_pTerrainMap->GetMapDirectory() : (std::string(MAP_ASSET_PATH) + m_strMapName);
}

/**
 * @brief Gets the height of the terrain at the specified world coordinates.
 *
 * @param fX The X coordinate in world space.
 * @param fZ The Z coordinate in world space.
 * @return The height (Y coordinate) of the terrain at the specified position.
 */
float CTerrainMapEditor::GetTerrainHeight(float fX, float fZ) const
{
	if (!m_pTerrainMap)
	{
		return 0.0f;
	}

	// Check if the coordinates are within the terrain map bounds
	if (fX < 0.0f || fZ < 0.0f || fX >= static_cast<float>(m_pTerrainMap->GetTerrainCountX() * TERRAIN_XSIZE) || fZ >= static_cast<float>(m_pTerrainMap->GetTerrainCountZ() * TERRAIN_ZSIZE))
	{
		return (0.0f);
	}

	// Get terrain tile size
	float fTerrainXSize = TERRAIN_XSIZE;
	float fTerrainZSize = TERRAIN_XSIZE;

	// Calculate terrain grid indices based on predefined terrain tile sizes
	int32_t iTerrainNumX = static_cast<int32_t>(fX / fTerrainXSize); // X-axis grid index
	int32_t iTerrainNumZ = static_cast<int32_t>(fZ / fTerrainZSize); // Z-axis grid index

	int32_t iTerrainNum;
	if (!m_pTerrainMap->GetTerrainNumByCoordinates(iTerrainNumX, iTerrainNumZ, &iTerrainNum))
	{
		return (0.0f);
	}

	CTerrain* pTerrain = nullptr;
	if (!m_pTerrainMap->GetTerrainPtr(iTerrainNum, &pTerrain))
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
float CTerrainMapEditor::GetHeight(float fX, float fZ) const
{
	if (!m_pTerrainMap)
	{
		return 0.0f;
	}

	return (GetTerrainHeight(fX, fZ));
}

/**
 * @brief Gets the picking coordinates based on the current ray.
 *
 * @param v3IntersectPt Output parameter for the intersection point.
 * @param iCellX Output parameter for the cell X coordinate.
 * @param iCellZ Output parameter for the cell Z coordinate.
 * @param iSubCellX Output parameter for the sub-cell X coordinate.
 * @param iSubCellZ Output parameter for the sub-cell Z coordinate.
 * @param iTerrainNumX Output parameter for the terrain number X coordinate.
 * @param iTerrainNumZ Output parameter for the terrain number Z coordinate.
 * @return true if the picking coordinates were successfully obtained; false otherwise.
 */
bool CTerrainMapEditor::GetPickingCoordinate(SVector3Df* v3IntersectPt, int32_t* iCellX, int32_t* iCellZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iTerrainNumX, int32_t* iTerrainNumZ)
{
	/*
	if (!m_pTerrainMap)
	{
		return false;
	}

	auto& screenMgr = CServiceLocator::Get<CScreenManager>();

	const SRay& rRay = screenMgr.GetRay();
	// Pointer to hold the specific terrain patch we are currently checking
	CTerrain* pTerrain = nullptr;

	// Extract the 3D start and end coordinates from the Ray object
	SVector3Df v3Start = rRay.GetOrigin(); // v3Start: Ray origin (camera)
	SVector3Df v3End = rRay.GetEndPoint(); // v3End: Ray destination (far plane)

	// Calculate the base step size (fAdd) based on the terrain's width (density)
	float fAdd = 1.0f / static_cast<float>(TERRAIN_XSIZE);

	// fT is the interpolation factor (0.0 = Ray Start, 1.0 = Ray End)
	float fT = 0.0f;

	// Loop until we reach the end of the ray or find an intersection
	while (fT < 1.0f)
	{
		SVector3Df v3CursorPos = EngineMath::Vec3Lerp(v3Start, v3End, fT); // v3CursorPos: The "marching" point
		int32_t iTerrainNum = 0;
		float fMultiplier = 1.0f;

		if (m_pTerrainMap->GetTerrainNum(v3CursorPos.x, v3CursorPos.z, &iTerrainNum))
		{
			if (m_pTerrainMap->GetTerrainPtr(iTerrainNum, &pTerrain))
			{
				float fMapHeight = pTerrain->GetHeight(v3CursorPos.x, std::fabs(v3CursorPos.z));
				if (fMapHeight >= v3CursorPos.y)
				{
					ConvertToMapCoordindates(v3CursorPos.x, v3CursorPos.z, iCellX, iCellZ, iSubCellX, iSubCellZ, iTerrainNumX, iTerrainNumZ);
					*v3IntersectPt = v3CursorPos;
					return (true);
				}
				else
				{
					fMultiplier = std::fmax(1.0f, 0.01f * (v3CursorPos.y - fMapHeight));
				}
			}
		}

		fT += fAdd * fMultiplier;
	}
	*/
	return (false);
}

/**
 * @brief Converts world coordinates to map cell and sub-cell indices.
 *
 * This function takes world coordinates (fX, fZ) and computes the corresponding
 * map cell indices (iCellX, iCellZ) and sub-cell indices (iSubCellX, iSubCellZ)
 * and terrain numbers (iTerrainNumX, iTerrainNumZ)
 * based on predefined cell scaling factors.
 *
 * @param fX The world X coordinate.
 * @param fZ The world Z coordinate.
 * @param iCellX Output parameter for the calculated cell X index.
 * @param iCellZ Output parameter for the calculated cell Z index.
 * @param iSubCellX Output parameter for the calculated sub-cell X index.
 * @param iSubCellZ Output parameter for the calculated sub-cell Z index.
 * @param iTerrainNumX Output parameter for the terrain number in the X direction.
 * @param iTerrainNumZ Output parameter for the terrain number in the Z direction.
 */
void CTerrainMapEditor::ConvertToMapCoordindates(float fX, float fZ, int32_t* iCellX, int32_t* iCellZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iTerrainNumX, int32_t* iTerrainNumZ)
{
	float fTerrainXSize = TERRAIN_XSIZE;
	float fTerrainZSize = TERRAIN_XSIZE;

	// Calculate terrain grid indices based on predefined terrain tile sizes
	*iTerrainNumX = static_cast<int32_t>(fX / fTerrainXSize); // X-axis grid index
	*iTerrainNumZ = static_cast<int32_t>(fZ / fTerrainZSize); // Z-axis grid index

	float fMaxX = TERRAIN_XSIZE;
	float fMaxZ = TERRAIN_ZSIZE;

	// Negative Values Not Allowed
	while (fX < 0.0f)
	{
		fX += fMaxX;
	}

	while (fZ < 0.0f)
	{
		fZ += fMaxZ;
	}

	// Out of Bounds not Allowed
	while (fX > fMaxX)
	{
		fX -= fMaxX;
	}
	while (fZ > fMaxZ)
	{
		fZ -= fMaxZ;
	}

	float fScale = 1.0f / static_cast<float>(CELL_SCALE_METER); // Inverse for slope calculations

	float fCellX = fX * fScale;
	float fCellZ = fZ * fScale;

	*iCellX = static_cast<int32_t>(fCellX); // fCellX
	*iCellZ = static_cast<int32_t>(fCellZ); // fCellZ

	float fRatioScale = static_cast<float>(HEIGHT_TILE_XRATIO) * fScale;

	float fSubCellX = fX * fRatioScale;
	float fSubCellZ = fZ * fRatioScale;

	*iSubCellX = static_cast<int32_t>(fSubCellX);
	*iSubCellZ = static_cast<int32_t>(fSubCellZ);

	*iSubCellX = (*iSubCellX) % HEIGHT_TILE_XRATIO;
	*iSubCellZ = (*iSubCellZ) % HEIGHT_TILE_ZRATIO;
}

void CTerrainMapEditor::DrawBrush(ETerrainBrushMode terrainBrushMode,
	int32_t iBrushShape,
	int32_t iBrushType, 
	int32_t iTerrainNumX,
	int32_t iTerrainNumZ,
	int32_t iCellX,
	int32_t iCellZ,
	int32_t iSubCellX,
	int32_t iSubCellZ,
	int32_t iBrushSize, 
	int32_t iBrushStrength,
	TerrainMaterialID materialID,
	EBrushPaintMode brushPaintMode,
	float fWaterHeight,
	bool bEraseWater)
{
	// 1. Convert local center point to absolute map-wide world cell coordinates
	int32_t iWorldCenterX = (iTerrainNumX * XSIZE) + iCellX;
	int32_t iWorldCenterZ = (iTerrainNumZ * ZSIZE) + iCellZ;

	// 2. Define the bounding box of the brush coverage
	int32_t iMinWorldX = iWorldCenterX - iBrushSize;
	int32_t iMaxWorldX = iWorldCenterX + iBrushSize;
	int32_t iMinWorldZ = iWorldCenterZ - iBrushSize;
	int32_t iMaxWorldZ = iWorldCenterZ + iBrushSize;

	// 3. Find which terrain chunks are overlapped by the bounding box
	int32_t iMinTerrainX = iMinWorldX / XSIZE;
	int32_t iMaxTerrainX = iMaxWorldX / XSIZE;
	int32_t iMinTerrainZ = iMinWorldZ / ZSIZE;
	int32_t iMaxTerrainZ = iMaxWorldZ / ZSIZE;

	// Handle negative coordinates gracefully if a brush stroke drifts past the 0,0 world origin
	if (iMinWorldX < 0)
	{
		iMinTerrainX = (iMinWorldX - XSIZE + 1) / XSIZE;
	}
	if (iMinWorldZ < 0)
	{
		iMinTerrainZ = (iMinWorldZ - ZSIZE + 1) / ZSIZE;
	}

	// 4. Loop over every unique terrain chunk covered by the brush bounding box
	for (int32_t tx = iMinTerrainX; tx <= iMaxTerrainX; ++tx)
	{
		for (int32_t tz = iMinTerrainZ; tz <= iMaxTerrainZ; ++tz)
		{
			int32_t targetTerrainNum;
			// Use your engine's safe coordinate accessor (No hardcoded linear math shifts!)
			if (!m_pTerrainMap->GetTerrainNumByCoordinates(tx, tz, &targetTerrainNum))
			{
				continue; // Not loaded or out of map bounds, skip safely
			}

			CTerrain* pTargetTerrain = nullptr;
			if (m_pTerrainMap->GetTerrainPtr(targetTerrainNum, &pTargetTerrain) && pTargetTerrain)
			{
				// 5. Convert world bounds back to the local coordinates of THIS specific terrain chunk
				int32_t localCellX = iWorldCenterX - (tx * XSIZE);
				int32_t localCellZ = iWorldCenterZ - (tz * ZSIZE);

				// Forward the instruction to the target patch
				switch (terrainBrushMode)
				{
					/*
					case ETerrainBrushMode::BRUSH_MODE_TERRAIN:
						pTargetTerrain->DrawHeightBrush(iBrushShape, iBrushType, localCellX, localCellZ, iBrushSize, iBrushStrength);
						break;
					case ETerrainBrushMode::BRUSH_MODE_MATERIALS:
						pTargetTerrain->DrawMaterialsBrush(iBrushShape, localCellX, localCellZ, iSubCellX, iSubCellZ, iBrushSize, iBrushStrength, materialID, brushPaintMode);
						break;
					case ETerrainBrushMode::BRUSH_MODE_WATER:
						pTargetTerrain->DrawWaterBrush(iBrushShape, localCellX, localCellZ, iSubCellX, iSubCellZ, iBrushSize, iBrushStrength, fWaterHeight, bEraseWater);
						break;
					case ETerrainBrushMode::BRUSH_MODE_ATTRIBUTES:
						pTargetTerrain->DrawWaterBrush(iBrushShape, localCellX, localCellZ, iSubCellX, iSubCellZ, iBrushSize, iBrushStrength, fWaterHeight, bEraseWater);
						break;
					*/

				default:
					break;
				}
			}
		}
	}
}