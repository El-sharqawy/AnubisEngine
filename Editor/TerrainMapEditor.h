#pragma once

#include "Terrain/include/TerrainMap/TerrainMap.h"

class CTerrainMapEditor
{
public:
	CTerrainMapEditor() = default;
	~CTerrainMapEditor() = default;

	void SetTerrainMap(CTerrainMap* pTerrainMap);
	CTerrainMap* GetTerrainMap();

	void SetTerrainsCount(int32_t iTerrainNumX, int32_t iTerrainNumZ);
	void GetTerrainsCount(int32_t& irTerrainNumX, int32_t& irTerrainNumZ) const;
	void SetBasePosXZ(int32_t iBaseX, int32_t iBaseZ);
	void GetBasePosXZ(int32_t& irBaseX, int32_t& irBaseZ) const;

	void SetMapName(const std::string& stMapName);

public:
	/**
	 * @brief Creates a default textureset file for the terrain map.
	 *
	 * This function checks if a textureset file already exists in the
	 * specified map directory. If not, it creates a new textureset
	 * file with default values.
	 *
	 * @param stMapName The name of the map directory.
	 * @return true if the textureset file was created successfully or
	 *         already exists; false otherwise.
	 */
	bool CreateMaterialsFile(const std::string& stMapName);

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
	bool CreateTerrainFiles(int32_t iTerrCoordX, int32_t iTerrCoordZ);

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
	bool SaveSettingsFile(const std::string& stMapName);

	/**
	 * @brief Saves all loaded terrains in the terrain map.
	 *
	 * This function iterates through all loaded terrains and calls
	 * their SaveTerrainProperties method to save their individual
	 * properties to files in the specified map directory.
	 *
	 * @return true if all terrains were saved successfully; false otherwise.
	 */
	bool SaveTerrains();

	std::string GetMapName() const;
	std::string GetMapDirectory() const;

	float GetTerrainHeight(float fX, float fZ) const;
	float GetHeight(float fX, float fZ) const;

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
	bool GetPickingCoordinate(SVector3Df* v3IntersectPt, int32_t* iCellX, int32_t* iCellZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iTerrainNumX, int32_t* iTerrainNumZ);

	void ConvertToMapCoordindates(float fX, float fZ, int32_t* iCellX, int32_t* iCellZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iTerrainNumX, int32_t* iTerrainNumZ);

	void DrawBrush(ETerrainBrushMode terrainBrushMode,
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
		bool bEraseWater);

private:
	CTerrainMap* m_pTerrainMap = nullptr;
	int32_t m_iTerrainCountX = 0;
	int32_t m_iTerrainCountZ = 0;
	int32_t m_iBasePositionX = 0;
	int32_t m_iBasePositionZ = 0;
	std::string m_strMapName;
};