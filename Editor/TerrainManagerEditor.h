#pragma once

#include "Terrain/include/TerrainManager/TerrainManager.h"
#include "Terrain/include/TerrainMap/TerrainMap.h"

class CTerrainMapEditor;

class CTerrainManagerEditor
{

	// Terrain Map Editor Accessors
public:
	CTerrainManagerEditor() = default;
	~CTerrainManagerEditor() = default;

	void Initialize(CTerrainManager* pTerrainManager);
	void Destroy();

	void Update(float deltaTime);
	void Render();
	bool LoadMap(const std::string& mapDir);

	bool IsMapReady() const;
	CTerrainMap* GetMapPtr() const;

	/**
	 * @brief Creates a new terrain map based on the specified parameters.
	 *
	 * This function checks if the new map size and name have been set.
	 * If not, it logs an error and returns false. If the map directory
	 * does not exist, it creates the necessary directories. It then
	 * initializes a new CTerrainMap instance, sets its properties,
	 * saves the settings file, and creates terrain files for each
	 * terrain in the map grid. If any step fails, it logs an error
	 * and returns false. Upon successful creation, it logs a success
	 * message and returns true.
	 *
	 * @return true if the map was created successfully; false otherwise.
	 */
	bool CreateNewMap();

	/**
	 * @brief Saves the current terrain map to disk.
	 *
	 * This function saves the terrain map's settings and terrains
	 * to the specified map folder. If no map name is provided,
	 * it uses the current map's name. It checks if the map folder
	 * exists and saves the settings and terrains accordingly.
	 *
	 * @param stMapName The name of the map folder to save to.
	 * @return true if the map was saved successfully; false otherwise.
	 */
	bool SaveMap(const std::string& stMapName = "");


	/**
	 * @brief Sets the new map name.
	 *
	 * @param stNewMapName The new map name to set.
	 */
	void SetNewMapName(const std::string& stNewMapName);

	/**
	 * @brief Sets the new map size.
	 *
	 * @param iNewMapSizeX The new map size in the X direction.
	 * @param iNewMapSizeZ The new map size in the Z direction.
	 */
	void SetNewMapSize(int32_t iNewMapSizeX, int32_t iNewMapSizeZ);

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
	bool SaveMapSettings(const std::string& stMapName);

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

	/**
	 * @brief Clears the new map creation data.
	 *
	 * This function resets the new map size and name
	 * to their default values.
	 */
	void ClearCreateData();

protected:
	CTerrainMapEditor*  m_pMapEditor;

	// New Map Properties
	int32_t m_iNewMapSizeX = 0;
	int32_t m_iNewMapSizeZ = 0;
	std::string m_strNewMapName = "";

	// Terrain Manager Editor
public:
	void ClearEditorData();
	void GetEditorData(int32_t* iEditX, int32_t* iEditZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iEditTerrainNumX, int32_t* iEditTerrainNumZ) const;

	void UpdateEditingPoint();
	void UpdateEditing();

	void EditMap();
	void EditMapMaterials();
	void EditMapWater();

	void RenderEditor();
	void RenderEditingPoint() const;
	void RenderEditingTerrain();

	void RenderEditingCircle(float fx, float fy, float fz, float fRadius, int32_t iStep);
	void RenderEditingSquare(float fxStart, float fzStart, float fxEnd, float fzEnd, int32_t iStep);

	void RenderPieceLine(float fxStart, float fzStart, float fxEnd, float fzEnd, int32_t iStep);

	// Accessors
	int32_t GetBrushType() const;
	void SetBrushType(int32_t iBrushType);

	int32_t GetBrushShape() const;
	void SetBrushShape(int32_t iBrushShape);

	int32_t GetBrushStrength() const;
	void SetBrushStrength(int32_t iBrushStr);

	int32_t GetBrushMaxStrength() const;
	void SetBrushMaxStrength(int32_t iBrushMaxStr);

	int32_t GetBrushSize() const;
	void SetBrushSize(int32_t iBrushSize);

	int32_t GetBrushMaxSize() const;
	void SetBrushMaxSize(int32_t iBrushMaxSize);

	bool IsEditingTerrain() const;
	void SetEditingTerrain(bool bEdit);

	bool IsEditingTerrainMode(ETerrainBrushMode brushMode) const;
	void SetEditingTerrainMode(ETerrainBrushMode bMode);

	TerrainMaterialID GetCurrentEditingMaterialID() const;
	void SetCurrentEditingMaterialID(TerrainMaterialID matID);

	EBrushPaintMode GetCurrentBrushPaintMode() const;
	void SetCurrentBrushPaintMode(EBrushPaintMode brushPaintMode);

	void SetTerarinManagerEdito(CTerrainManager* pTerrainsManager);

	CTerrainManager* GetTerrainManager();
	const CTerrainManager* GetTerrainManager() const;

protected:
	CTerrainManager* m_pTerrainsMgr = nullptr;   // composition

	// Brush Vars
	int32_t m_iBrushType = 0;
	int32_t m_iBrushShape = 0;
	int32_t m_iBrushStrength = 0;
	int32_t m_iBrushMaxStrength = 0;
	int32_t m_iBrushSize = 0;
	int32_t m_iBrushMaxSize = 0;

	// Edit Vars
	int32_t m_iEditX = 0;
	int32_t m_iEditZ = 0;
	int32_t m_iSubCellX = 0;
	int32_t m_iSubCellZ = 0;
	int32_t m_iEditTerrainNumX = 0;
	int32_t m_iEditTerrainNumZ = 0;
	SVector3Df m_v3PickingPoint = Vector3D(0.0f);
	SVector3Df m_v3IntersectPoint = Vector3D(0.0f);
	float m_fNextEditTime = 0.0f; // next allowed time in seconds

	// Editing States
	bool m_bIsEditingTerrain = false;
	ETerrainBrushMode m_eEditingTerrainMode = ETerrainBrushMode::BRUSH_MODE_TERRAIN;
	TerrainMaterialID m_uiCurrentMaterialID = 0;
	EBrushPaintMode m_eBrushPaintMode = EBrushPaintMode::BRUSH_PAINT_MODE;
	float m_fCurrentWaterHeight = 5.0f;
	bool m_bIsErasingWater = false;
};