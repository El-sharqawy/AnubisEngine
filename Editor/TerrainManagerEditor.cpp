#include "Stdafx.h"
#include "TerrainManagerEditor.h"
#include "Core/include/Logging/LogManager.h"
#include "Core/include/Time/TimerManager.h"
#include "Core/include/Input/InputManager.h"
#include "TerrainMapEditor.h"

void CTerrainManagerEditor::Initialize(CTerrainManager* pTerrainManager)
{
	m_pTerrainsMgr = pTerrainManager;
	m_pMapEditor = AnubisNew(CTerrainMapEditor, MEM_TAG_TERRAIN);

	ClearCreateData();
	ClearEditorData();
}

void CTerrainManagerEditor::Destroy()
{
	AnubisSafeDelete(m_pMapEditor);
}

void CTerrainManagerEditor::Update(float deltaTime)
{
	auto& inputMgr = CServiceLocator::Get<CInputManager>();
	auto& timerMgr = CServiceLocator::Get<CTimerManager>();

	float now = timerMgr.GetElapsedTimeF(); // total time since start

	if (inputMgr.IsMouseDown(EMouseButton::MOUSE_BUTTON_LEFT))
	{
		// Only edit if current time passed the scheduled time
		EditMap();
	}
}

void CTerrainManagerEditor::Render()
{
	if (!m_pTerrainsMgr || !m_pMapEditor)
	{
		return;
	}

	RenderEditor();    // brush, overlays
}


bool CTerrainManagerEditor::LoadMap(const std::string& mapDir)
{
	if (!m_pTerrainsMgr)
		return false;

	if (!m_pTerrainsMgr->LoadMap(mapDir))
	{
		return false;
	}

	// Refresh map editor to point at the new map
	CTerrainMap* pMap = m_pTerrainsMgr->GetMapPtr();
	if (!m_pMapEditor)
	{
		m_pMapEditor = AnubisNew(CTerrainMapEditor, MEM_TAG_TERRAIN);
	}

	m_pMapEditor->SetTerrainMap(pMap);

	return true;
}

bool CTerrainManagerEditor::IsMapReady() const
{
	if (!m_pTerrainsMgr)
		return false;

	return (m_pTerrainsMgr->IsMapReady());
}

CTerrainMap* CTerrainManagerEditor::GetMapPtr() const
{
	if (!m_pTerrainsMgr)
		return nullptr;

	return m_pTerrainsMgr->GetMapPtr();
}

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
bool CTerrainManagerEditor::CreateNewMap()
{
	if (m_iNewMapSizeX == 0 || m_iNewMapSizeZ == 0 || m_strNewMapName.length() == 0)
	{
		syserr("Set Map Data First before creating it!");
		return (false);
	}

	std::string stMapPath = MAP_ASSET_PATH + m_strNewMapName;
	if (!std::filesystem::exists(stMapPath))
	{
		std::filesystem::create_directories(stMapPath);  // Creates parent directories too
	}

	CTerrainMapEditor* pNewMap = AnubisNew(CTerrainMapEditor, MEM_TAG_TERRAIN);
	pNewMap->SetTerrainsCount(m_iNewMapSizeX, m_iNewMapSizeZ);
	pNewMap->SetMapName(m_strNewMapName);

	if (!pNewMap->SaveSettingsFile(stMapPath))
	{
		syserr("Failed to Save Settings File for map {}", m_strNewMapName);
		return (false);
	}

	if (!pNewMap->CreateMaterialsFile(m_strNewMapName))
	{
		syserr("Failed to save terrain materialss for map {}", m_strNewMapName);
		return (false);
	}

	for (int32_t iTerrainZ = 0; iTerrainZ < m_iNewMapSizeZ; iTerrainZ++)
	{
		for (int32_t iTerrainX = 0; iTerrainX < m_iNewMapSizeX; iTerrainX++)
		{
			if (!pNewMap->CreateTerrainFiles(iTerrainX, iTerrainZ))
			{
				syserr("Failed to Create at terrain: {}, {}", iTerrainX, iTerrainZ);
				return (false);
			}
		}
	}

	syslog("Map {} Created Successfully with size ({}, {})", m_strNewMapName.c_str(), m_iNewMapSizeX, m_iNewMapSizeZ);
	AnubisSafeDelete(pNewMap);

	return (true);
}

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
bool CTerrainManagerEditor::SaveMap(const std::string& stMapName)
{
	std::string stMapFolder;

	if (stMapName.length() == 0)
	{
		if (m_pMapEditor->GetMapDirectory().length() == 0)
		{
			syserr("Failed to Get Map Dir!");
			return (false);
		}

		stMapFolder = m_pMapEditor->GetMapDirectory();
	}
	else
	{
		stMapFolder = stMapName;
	}

	if (!std::filesystem::is_directory(stMapFolder))
	{
		syserr("Failed to Find or Create Map Folder!");
		return (false);
	}

	// Save Map Terrains Properties
	if (!SaveMapSettings(stMapFolder))
	{
		syserr("Failed to Save Map Settings!");
		return (false);
	}

	// Save Terrains
	if (!SaveTerrains())
	{
		syserr("Failed to Save Map Terrains!");
		return (false);
	}

	return (true);
}

/**
 * @brief Sets the new map name.
 *
 * @param stNewMapName The new map name to set.
 */
void CTerrainManagerEditor::SetNewMapName(const std::string& stNewMapName)
{
	m_strNewMapName = stNewMapName;
}

/**
 * @brief Sets the new map size.
 *
 * @param iNewMapSizeX The new map size in the X direction.
 * @param iNewMapSizeZ The new map size in the Z direction.
 */
void CTerrainManagerEditor::SetNewMapSize(int32_t iNewMapSizeX, int32_t iNewMapSizeZ)
{
	m_iNewMapSizeX = iNewMapSizeX;
	m_iNewMapSizeZ = iNewMapSizeZ;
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
bool CTerrainManagerEditor::SaveMapSettings(const std::string& stMapName)
{
	if (!m_pMapEditor->SaveSettingsFile(stMapName))
	{
		syserr("Terrain Manager Failed to Save Map Settings File for map {}", stMapName.c_str());
		return (false);
	}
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
bool CTerrainManagerEditor::SaveTerrains()
{
	if (!m_pMapEditor->SaveTerrains())
	{
		syserr("Terrain Manager Failed to Save Map Terrains");
		return (false);
	}
	return (true);
}

/**
 * @brief Clears the new map creation data.
 *
 * This function resets the new map size and name
 * to their default values.
 */
void CTerrainManagerEditor::ClearCreateData()
{
	m_iNewMapSizeX = 0;
	m_iNewMapSizeZ = 0;
	m_strNewMapName.clear();
}

void CTerrainManagerEditor::ClearEditorData()
{
	m_iBrushType = BRUSH_TYPE_NONE;
	m_iBrushShape = BRUSH_SHAPE_CIRCLE;
	m_iBrushStrength = 10;
	m_iBrushMaxStrength = 250;
	m_iBrushSize = 5;
	m_iBrushMaxSize = 250;

	m_iEditX = 0;
	m_iEditZ = 0;
	m_iSubCellX = 0;
	m_iSubCellZ = 0;
	m_iEditTerrainNumX = 0;
	m_iEditTerrainNumZ = 0;

	m_v3PickingPoint = SVector3Df(0.0f);
	m_v3IntersectPoint = SVector3Df(0.0f);

	m_bIsEditingTerrain = true;

	SetEditingTerrainMode(ETerrainBrushMode::BRUSH_MODE_NONE);
}

void CTerrainManagerEditor::GetEditorData(int32_t* iEditX, int32_t* iEditZ, int32_t* iSubCellX, int32_t* iSubCellZ, int32_t* iEditTerrainNumX, int32_t* iEditTerrainNumZ) const
{
	*iEditX = m_iEditX;
	*iEditZ = m_iEditZ;
	*iSubCellX = m_iSubCellX;
	*iSubCellZ = m_iSubCellZ;
	*iEditTerrainNumX = m_iEditTerrainNumX;
	*iEditTerrainNumZ = m_iEditTerrainNumZ;
}

void CTerrainManagerEditor::UpdateEditingPoint()
{
	if (!m_pMapEditor)
	{
		return;
	}

	SVector3Df v3Intersect;
	if (m_pMapEditor->GetPickingCoordinate(
		&v3Intersect,
		&m_iEditX,
		&m_iEditZ,
		&m_iSubCellX,
		&m_iSubCellZ,
		&m_iEditTerrainNumX,
		&m_iEditTerrainNumZ))
	{
		m_v3IntersectPoint = v3Intersect;
	}
}

void CTerrainManagerEditor::UpdateEditing()
{
	if (IsEditingTerrain())
	{
		EditMap();
	}
}

void CTerrainManagerEditor::EditMap()
{
	if (!GetTerrainManager())
	{
		return;
	}

	if (!GetTerrainManager()->IsMapReady())
	{
		return;
	}

	m_pMapEditor->DrawBrush(m_eEditingTerrainMode, m_iBrushShape, m_iBrushType, m_iEditTerrainNumX, m_iEditTerrainNumZ, m_iEditX, m_iEditZ, m_iSubCellX, m_iSubCellZ, m_iBrushSize, m_iBrushStrength, m_uiCurrentMaterialID, m_eBrushPaintMode, m_fCurrentWaterHeight, m_bIsErasingWater);
}

void CTerrainManagerEditor::EditMapMaterials()
{
	if (!GetTerrainManager())
	{
		return;
	}

	if (!GetTerrainManager()->IsMapReady())
	{
		return;
	}
}

void CTerrainManagerEditor::EditMapWater()
{
	if (!GetTerrainManager())
	{
		return;
	}

	if (!GetTerrainManager()->IsMapReady())
	{
		return;
	}
}

void CTerrainManagerEditor::SetTerarinManagerEdito(CTerrainManager* pTerrainsManager)
{
	m_pTerrainsMgr = pTerrainsManager;
}

CTerrainManager* CTerrainManagerEditor::GetTerrainManager()
{
	return (m_pTerrainsMgr);
}

const CTerrainManager* CTerrainManagerEditor::GetTerrainManager() const
{
	return (m_pTerrainsMgr);
}

void CTerrainManagerEditor::RenderEditor()
{
	if (IsEditingTerrain())
	{
		UpdateEditingPoint();

		RenderEditingPoint();

		RenderEditingTerrain();
	}
}

void CTerrainManagerEditor::RenderEditingPoint() const
{
	SVector4Df v4PickingPointColor{ 0.0f, 1.0f, 1.0f, 1.0f };
	float fCellScale = static_cast<float>(CELL_SCALE_METER);

/*
	renderer.SetDiffuseColor(v4PickingPointColor); // Cyan color

	renderer.RenderLine3D(
		m_v3IntersectPoint.x, m_v3IntersectPoint.y, m_v3IntersectPoint.z - fCellScale,
		m_v3IntersectPoint.x, m_v3IntersectPoint.y, m_v3IntersectPoint.z + fCellScale);	// Z Axis
	renderer.RenderLine3D(
		m_v3IntersectPoint.x - fCellScale, m_v3IntersectPoint.y, m_v3IntersectPoint.z,
		m_v3IntersectPoint.x + fCellScale, m_v3IntersectPoint.y, m_v3IntersectPoint.z);	// X Axis
	renderer.RenderLine3D(
		m_v3IntersectPoint.x, m_v3IntersectPoint.y - fCellScale, m_v3IntersectPoint.z,
		m_v3IntersectPoint.x, m_v3IntersectPoint.y + fCellScale, m_v3IntersectPoint.z);	// Y Axis
*/
}

void CTerrainManagerEditor::RenderEditingTerrain()
{
	int32_t iBrushSize = GetBrushSize();
	GLbyte bBrushShape = GetBrushShape();

	float fY, fLeft, fRight, fTop, fBottom;

	float fX = static_cast<float>(m_iEditX * CELL_SCALE_METER + m_iEditTerrainNumX * TERRAIN_XSIZE);
	float fZ = static_cast<float>(m_iEditZ * CELL_SCALE_METER + m_iEditTerrainNumZ * TERRAIN_ZSIZE);

	// Get reference to outdoor map
	fY = m_pMapEditor->GetTerrainHeight(fX, fZ) + 0.1f;

	fLeft = static_cast<float>((m_iEditX - iBrushSize) * CELL_SCALE_METER + m_iEditTerrainNumX * TERRAIN_XSIZE);
	fRight = static_cast<float>((m_iEditX + iBrushSize) * CELL_SCALE_METER + m_iEditTerrainNumX * TERRAIN_XSIZE);
	fTop = static_cast<float>((m_iEditZ - iBrushSize) * CELL_SCALE_METER + m_iEditTerrainNumZ * TERRAIN_ZSIZE);
	fBottom = static_cast<float>((m_iEditZ + iBrushSize) * CELL_SCALE_METER + m_iEditTerrainNumZ * TERRAIN_ZSIZE);

	m_v3PickingPoint = SVector3Df(fX, fY, fZ);

	/*
	auto& renderer = CServiceLocator::Get<CDebugRenderer>();

	SVector4Df v4EditingCenterColor{ 1.0f, 0.0f, 0.0f, 1.0f };
	renderer.SetDiffuseColor(v4EditingCenterColor);

	renderer.RenderLine3D(fX - 1.0f, fY, fZ, fX + 1.0f, fY, fZ);
	renderer.RenderLine3D(fX, fY - 1.0f, fZ, fX, fY + 1.0f, fZ);
	renderer.RenderLine3D(fX, fY, fZ - 1.0f, fX, fY, fZ + 1.0f);
	*/

	// Render Circle
	if (bBrushShape == BRUSH_SHAPE_CIRCLE)
	{
		float fRadius = static_cast<float>(iBrushSize * CELL_SCALE_METER);
		RenderEditingCircle(fX, fY, fZ, fRadius, 64);
	}
	else if (bBrushShape == BRUSH_SHAPE_SQUARE)
	{
		RenderEditingSquare(fLeft, fTop, fRight, fBottom, iBrushSize * 2);
	}

}

void CTerrainManagerEditor::RenderEditingCircle(float fX, float fY, float fZ, float fRadius, int32_t iStep)
{
	/*
	auto& renderer = CServiceLocator::Get<CDebugRenderer>();
	renderer.SetDiffuseColor(0.0f, 1.0f, 0.0f, 1.0f);
	renderer.RenderCircle2D(fX, fY, fZ, fRadius, iStep, true);
	*/
}

void CTerrainManagerEditor::RenderEditingSquare(float fxStart, float fzStart, float fxEnd, float fzEnd, int32_t iStep)
{
	/*
	auto& renderer = CServiceLocator::Get<CDebugRenderer>();
	renderer.SetDiffuseColor(0.0f, 1.0f, 0.0f, 1.0f);

	RenderPieceLine(fxStart, fzStart, fxEnd, fzStart, iStep);
	RenderPieceLine(fxStart, fzEnd, fxEnd, fzEnd, iStep);
	RenderPieceLine(fxStart, fzStart, fxStart, fzEnd, iStep);
	RenderPieceLine(fxEnd, fzStart, fxEnd, fzEnd, iStep);
	*/
}

void CTerrainManagerEditor::RenderPieceLine(float fxStart, float fzStart, float fxEnd, float fzEnd, int32_t iStep)
{
	/*
	auto& renderer = CServiceLocator::Get<CDebugRenderer>();
	float fxStep = (fxEnd - fxStart) / static_cast<float>(iStep);
	float fzStep = (fzEnd - fzStart) / static_cast<float>(iStep);

	for (int32_t i = 0; i < iStep; i++)
	{
		float fX = fxStart + i * fxStep;
		float fZ = fzStart + i * fzStep;

		float fCurHeight = m_pMapEditor->GetTerrainHeight(fX, fZ) + 0.1f;
		float fNextHeight = m_pMapEditor->GetTerrainHeight(fX + fxStep, fZ + fzStep) + 0.1f;
		renderer.RenderLine3D(fX, fCurHeight, fZ, fX + fxStep, fNextHeight, (fZ + fzStep));
	}
	*/
}

int32_t CTerrainManagerEditor::GetBrushType() const
{
	return (m_iBrushType);
}

void CTerrainManagerEditor::SetBrushType(int32_t iBrushType)
{
	m_iBrushType = iBrushType;
}

int32_t CTerrainManagerEditor::GetBrushShape() const
{
	return (m_iBrushShape);
}

void CTerrainManagerEditor::SetBrushShape(int32_t iBrushShape)
{
	m_iBrushShape = iBrushShape;
}

int32_t CTerrainManagerEditor::GetBrushStrength() const
{
	return (m_iBrushStrength);
}

void CTerrainManagerEditor::SetBrushStrength(int32_t iBrushStr)
{
	if (iBrushStr < 0)
	{
		iBrushStr = 1;
	}
	else if (iBrushStr > m_iBrushMaxStrength)
	{
		iBrushStr = m_iBrushMaxStrength;
	}

	m_iBrushStrength = iBrushStr;
}

int32_t CTerrainManagerEditor::GetBrushMaxStrength() const
{
	return (m_iBrushMaxStrength);
}

void CTerrainManagerEditor::SetBrushMaxStrength(int32_t iBrushMaxStr)
{
	m_iBrushMaxStrength = iBrushMaxStr;
}

int32_t CTerrainManagerEditor::GetBrushSize() const
{
	return (m_iBrushSize);
}

void CTerrainManagerEditor::SetBrushSize(int32_t iBrushSize)
{
	if (iBrushSize < 0)
	{
		iBrushSize = 1;
	}
	else if (iBrushSize > m_iBrushMaxSize)
	{
		iBrushSize = m_iBrushMaxSize;
	}

	m_iBrushSize = iBrushSize;
}

int32_t CTerrainManagerEditor::GetBrushMaxSize() const
{
	return (m_iBrushMaxSize);
}

void CTerrainManagerEditor::SetBrushMaxSize(int32_t iBrushMaxSize)
{
	m_iBrushMaxSize = iBrushMaxSize;
}

bool CTerrainManagerEditor::IsEditingTerrain() const
{
	return (m_bIsEditingTerrain);
}

void CTerrainManagerEditor::SetEditingTerrain(bool bEdit)
{
	m_bIsEditingTerrain = bEdit;
}

bool CTerrainManagerEditor::IsEditingTerrainMode(ETerrainBrushMode brushMode) const
{
	return (m_eEditingTerrainMode == brushMode);
}

void CTerrainManagerEditor::SetEditingTerrainMode(ETerrainBrushMode bMode)
{
	m_eEditingTerrainMode = bMode;
}

TerrainMaterialID CTerrainManagerEditor::GetCurrentEditingMaterialID() const
{
	return (m_uiCurrentMaterialID);
}

void CTerrainManagerEditor::SetCurrentEditingMaterialID(TerrainMaterialID matID)
{
	m_uiCurrentMaterialID = matID;
}

EBrushPaintMode CTerrainManagerEditor::GetCurrentBrushPaintMode() const
{
	return (m_eBrushPaintMode);
}

void CTerrainManagerEditor::SetCurrentBrushPaintMode(EBrushPaintMode brushPaintMode)
{
	m_eBrushPaintMode = brushPaintMode;
}

