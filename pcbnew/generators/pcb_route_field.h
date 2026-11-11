/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef PCB_ROUTE_FIELD_H
#define PCB_ROUTE_FIELD_H

#include <memory>
#include <set>
#include <string>
#include <vector>

#include <pcb_generator.h>
#include <router/field_def.h>

struct FIELD_METERS;
struct FIELD_RESULT;
struct FIELD_SCENE;


/**
 * A routed field (Route Field): its description (shapes and their snaps, layer roles,
 * settings: FIELD_DEF) and its copper as members, so it can be edited again (the Route Field
 * mode, its overlay and handles as they were) and planned again against the board as it is
 * (when a snapped part moves, when pads' nets change, or on demand).  Named PCB_ROUTE_FIELD:
 * PCB_FIELD is KiCad's footprint text field.
 *
 * A plan again that would be worse (fewer connections, or more left out) is not put in: the
 * old copper stays and the field says it needs attention, and why.
 *
 * In the board file a field is a plain group, the description in a custom property
 * (FILE_PROPERTY), as PCB_BRAID: KiCad without Route Field reads its copper as a group of
 * tracks and vias and keeps the property when it saves.
 */
class PCB_ROUTE_FIELD : public PCB_GENERATOR
{
public:
    static const wxString GENERATOR_TYPE;
    static const wxString DISPLAY_NAME;

    /// The group custom property the description is kept under in the board file.
    static const wxString FILE_PROPERTY;

    /// The generator property holding the description (JSON) for the generic paths.
    static constexpr const char* DEFINITION_KEY = "route_field";

    PCB_ROUTE_FIELD( BOARD_ITEM* aParent = nullptr );

    wxString GetGeneratorType() const override { return GENERATOR_TYPE; }

    wxString GetItemDescription( UNITS_PROVIDER* aUnitsProvider, bool aFull ) const override;
    wxString GetFriendlyName() const override { return wxString( _( "Route Field" ) ); }
    wxString GetPluralName() const override { return wxString( _( "Route Fields" ) ); }
    wxString GetCommitMessage() const override { return _( "Update Route Field" ); }

    EDA_ITEM* Clone() const override { return new PCB_ROUTE_FIELD( *this ); }

    const BOX2I GetBoundingBox() const override { return PCB_GROUP::GetBoundingBox(); }
    const BOX2I ViewBBox() const override { return GetBoundingBox(); }

    /// On every copper layer its copper is on (the group base only on LAYER_ANCHOR).
    std::vector<int> ViewGetLayers() const override;

    /// Hit where any of its copper is (its copper is not selectable on its own).
    bool HitTest( const VECTOR2I& aPosition, int aAccuracy = 0 ) const override;
    bool HitTest( const BOX2I& aRect, bool aContained, int aAccuracy = 0 ) const override;
    bool HitTest( const SHAPE_LINE_CHAIN& aPoly, bool aContained ) const override;

    bool IsSelectableAsConnected() const override { return true; }

    bool LayerFollowsMembers() const override { return false; }

    /// The shapes move with the copper (snapped points follow their parts anyway).
    void Move( const VECTOR2I& aMoveVector ) override;
    void Rotate( const VECTOR2I& aRotCentre, const EDA_ANGLE& aAngle ) override;
    void Flip( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection ) override;
    void Mirror( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection ) override;

    // ---- The generator tool's calls: Update plans again from the description ----

    void EditStart( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    bool Update( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    void EditFinish( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    void EditCancel( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;

    /// Delete the field and its copper.
    void Remove( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;

    /// Edit it again in Route Field (double-click, E).
    void ShowPropertiesDialog( PCB_BASE_EDIT_FRAME* aEditFrame ) override;

    const STRING_ANY_MAP GetProperties() const override;
    void SetProperties( const STRING_ANY_MAP& aProps ) override;

    std::vector<std::pair<wxString, wxVariant>> GetRowData() override;

    void GetMsgPanelInfo( EDA_DRAW_FRAME* aFrame, std::vector<MSG_PANEL_ITEM>& aList ) override;

    // ---- The description ----

    const FIELD_DEF& Def() const { return m_def; }
    void             SetDef( const FIELD_DEF& aDef ) { m_def = aDef; }

    std::vector<BOARD_ITEM*> Copper() const;

    /// Its copper's UUIDs (the scene leaves them out: they are the field's own).
    std::set<KIID> CopperIds() const;

    /**
     * Take what was built: the plan's numbers, and the board's signature now (so the next
     * check sees no change).  Clears any need for attention.
     */
    void TakeBuilt( const FIELD_METERS& aMeters, const std::string& aDigest, BOARD* aBoard );

    /**
     * Plan again from the description against aBoard as it is (its own copper left out, snaps
     * followed), on this thread.  When the plan is no worse than what was built, aNew holds
     * the new copper (parented to aBoard, not added) and the description and numbers are the
     * new ones; true.  Else aWhy says why and nothing changes but the attention.
     */
    bool Replan( BOARD* aBoard, std::vector<BOARD_ITEM*>& aNew, wxString& aWhy );

    /// A digest of copper: every track's and via's net, layers and geometry, sorted.
    static std::string CopperDigest( const std::vector<BOARD_ITEM*>& aItems );

    // ---- Changes on the board ----

    /**
     * What the copper was planned for, in words: each snapped part's place and turn, and every
     * pad's net.  Differs after a snapped part moved or Update PCB changed pads' nets.
     */
    std::string Signature( BOARD* aBoard ) const;

    /// Changed since the copper was built, and not since the last try that failed.
    bool NeedsReplan( BOARD* aBoard ) const;

    void SetTried( const std::string& aSignature ) { m_triedSignature = aSignature; }

    // ---- Status ----

    const wxString& Attention() const { return m_attention; }
    bool            NeedsAttention() const { return !m_attention.IsEmpty(); }
    void            SetAttention( const wxString& aWhy ) { m_attention = aWhy; }
    wxString        GetStatusText() const;

    int Connections() const { return m_connections; }
    int Needed() const { return m_needed; }
    int LeftOut() const { return m_leftOut; }

    std::string ToJson() const;
    bool        FromJson( const std::string& aJson );

protected:
    void swapData( BOARD_ITEM* aImage ) override;

private:
    void transformPoints( const std::function<void( VECTOR2I& )>& aTransform );

    FIELD_DEF                m_def;

    // What was built
    int                      m_connections = 0;
    int                      m_needed = 0;
    int                      m_leftOut = 0;
    std::string              m_digest;
    std::string              m_builtSignature;
    std::string              m_triedSignature;
    wxString                 m_attention;

    // An Update's new copper, until EditFinish() puts it in place
    std::vector<BOARD_ITEM*> m_pending;
    bool                     m_pendingValid = false;
};

#endif // PCB_ROUTE_FIELD_H
