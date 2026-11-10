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

#ifndef PCB_BRAID_H
#define PCB_BRAID_H

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include <pcb_generator.h>
#include <router/pns_braid_placer.h>

class PAD;
class PNS_KICAD_IFACE_BASE;

namespace PNS
{
class NODE;
class ROUTER;
}


/**
 * An accepted braid bundle: its tracks and vias as members, and everything that shaped them,
 * so it can be edited again (the braid edit mode, handles and panel as they were) and built
 * again against the board as it is now (Update, and on its own after a pin swap).
 *
 * The definition is what BRAID_PLACER is given: the start pads, the panel's values (as the
 * project's BRAID_SETTINGS keeps them, the same keys), and the edits on the spine (BRAID_PLACER::
 * EDITS: spine, stage nudges, hand-made groups, peel exits, the layer change, the chosen other
 * layer, detour hints).  Nets are kept by name; pads by their UUID, with their footprint's UUID,
 * reference and pad number to find them again when the UUID is gone (a footprint replaced from
 * its library).
 *
 * In the board file a braid is a plain group, the definition in a custom property
 * (FILE_PROPERTY): KiCad without the braid router reads its copper as a group of tracks and vias
 * and keeps the property when it saves.
 */
class PCB_BRAID : public PCB_GENERATOR
{
public:
    static const wxString GENERATOR_TYPE;
    static const wxString DISPLAY_NAME;

    /// The group custom property the definition is kept under in the board file.
    static const wxString FILE_PROPERTY;

    /// The generator property holding the definition (JSON) for the generic paths.
    static constexpr const char* DEFINITION_KEY = "braid";

    PCB_BRAID( BOARD_ITEM* aParent = nullptr );

    wxString GetGeneratorType() const override { return GENERATOR_TYPE; }

    wxString GetItemDescription( UNITS_PROVIDER* aUnitsProvider, bool aFull ) const override;
    wxString GetFriendlyName() const override { return wxString( _( "Braid" ) ); }
    wxString GetPluralName() const override { return wxString( _( "Braids" ) ); }
    wxString GetCommitMessage() const override { return _( "Update Braid" ); }

    EDA_ITEM* Clone() const override { return new PCB_BRAID( *this ); }

    const BOX2I GetBoundingBox() const override { return PCB_GROUP::GetBoundingBox(); }
    const BOX2I ViewBBox() const override { return GetBoundingBox(); }

    /**
     * The group base registers only on LAYER_ANCHOR, which VIEW::Query skips: box select and
     * select-all would never see the braid.  It is on every copper layer its copper is on.
     */
    std::vector<int> ViewGetLayers() const override;

    /**
     * A braid's copper is never selectable on its own (it is a generator's), so the braid has
     * to answer for it: it is hit where any of its copper is.  The group base hits nothing,
     * which left a committed braid impossible to click, box, select or reopen.
     */
    bool HitTest( const VECTOR2I& aPosition, int aAccuracy = 0 ) const override;
    bool HitTest( const BOX2I& aRect, bool aContained, int aAccuracy = 0 ) const override;
    bool HitTest( const SHAPE_LINE_CHAIN& aPoly, bool aContained ) const override;

    /// A connected selection crossing the braid takes it in, as a tuning pattern.
    bool IsSelectableAsConnected() const override { return true; }

    bool LayerFollowsMembers() const override { return false; }

    /// The spine moves with the copper; the copper is built again to fit the pads (its built
    /// pads are forgotten, so the next check sees a change).
    void Move( const VECTOR2I& aMoveVector ) override;
    void Rotate( const VECTOR2I& aRotCentre, const EDA_ANGLE& aAngle ) override;
    void Flip( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection ) override;
    void Mirror( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection ) override;

    // ---- The generator tool's calls: Update builds again from the definition ----

    void EditStart( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    bool Update( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    void EditFinish( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;
    void EditCancel( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;

    /// Delete the braid and its copper.
    void Remove( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit ) override;

    /// Edit it again in the braid mode (the router tool's EditBraid action).
    void ShowPropertiesDialog( PCB_BASE_EDIT_FRAME* aEditFrame ) override;

    const STRING_ANY_MAP GetProperties() const override;
    void SetProperties( const STRING_ANY_MAP& aProps ) override;

    std::vector<std::pair<wxString, wxVariant>> GetRowData() override;

    void GetMsgPanelInfo( EDA_DRAW_FRAME* aFrame, std::vector<MSG_PANEL_ITEM>& aList ) override;

    // ---- The definition ----

    /// A pad as the braid finds it again.
    struct PAD_REF
    {
        KIID     m_pad;
        KIID     m_footprint;
        wxString m_reference;
        wxString m_number;
        wxString m_net;      ///< Its net when the copper was built.
        VECTOR2I m_pos;      ///< Where it was then.
    };

    /**
     * Take the definition from a placer that has just committed (or is editing) a bundle: its
     * start pads, layers, the panel's values, the edits, and what was built (nets, destinations,
     * connected nets).  aBoard holds the pads.  Clears any need for attention.
     */
    void TakeFrom( const PNS::BRAID_PLACER& aPlacer, PNS_KICAD_IFACE_BASE& aIface, BOARD* aBoard );

    /// Hand the panel's values to aPlacer (as BRAID_SETTINGS::ApplyTo()).
    void ApplySettingsTo( PNS::BRAID_PLACER& aPlacer ) const;

    /**
     * The edits with nets as aBoard has them (by name).  Hand-made groups naming a net the
     * bundle no longer has are dropped (the plan goes automatic); peel exits of such nets too.
     */
    PNS::BRAID_PLACER::EDITS Edits( BOARD* aBoard, PNS_KICAD_IFACE_BASE& aIface,
                                    const std::vector<PNS::ITEM*>& aStartPads ) const;

    /// The start pads found on aBoard, in order; a pad no longer there is left out (aMissing
    /// counts them).
    std::vector<PAD*> FindStartPads( BOARD* aBoard, int* aMissing = nullptr ) const;

    /// A pad found again: by UUID, else by its footprint (UUID, then reference) and number.
    static PAD* FindPad( BOARD* aBoard, const PAD_REF& aRef );

    static PAD_REF MakePadRef( const PAD* aPad );

    const std::vector<PAD_REF>&  StartPads() const { return m_startPads; }
    const std::vector<VECTOR2I>& Spine() const { return m_edits.m_spine; }
    PCB_LAYER_ID                 FrontLayer() const { return m_front; }
    PCB_LAYER_ID                 OtherLayer() const { return m_other; }
    VIATYPE                      ViaType() const { return m_viaType; }
    const std::vector<wxString>& BuiltNets() const { return m_builtNets; }
    const std::vector<wxString>& ConnectedNets() const { return m_connectedNets; }
    const std::vector<PAD_REF>&  Destinations() const { return m_dests; }

    /// The panel's values, as the project file's "board.braid" section keeps them.
    nlohmann::json Settings() const;

    // ---- Building again ----

    /**
     * Take the braid's own copper out of aWorld (the router's world, synced to the board), so
     * its checks see the board without it and its pads unconnected.
     */
    void TakeOutOfWorld( PNS::NODE* aWorld ) const;

    /**
     * Start editing the braid in aRouter (braid mode): its own copper taken out of the world
     * (synced to aBoard), its start pads found again, the sizes and layer pair as built, the
     * panel's values and the edits handed to the placer.  Returns the placer, editing, or null
     * with aWhy (the routing stopped).  aMissing counts start pads no longer on the board.
     */
    PNS::BRAID_PLACER* StartEditing( PNS::ROUTER* aRouter, PNS_KICAD_IFACE_BASE& aIface,
                                     BOARD* aBoard, wxString& aWhy, int* aMissing = nullptr );

    /**
     * Build the bundle again from the definition, against aRouter's world as it is (synced to
     * aBoard; the braid's own copper is taken out here).  When the bundle is clean and no worse
     * than the one built before (every net it connected still connected, no collision, nothing
     * refused) it is committed through aRouter, so aIface's AddItem() receives every piece, and
     * the definition takes what was built; true.  Else nothing is committed and aWhy says why.
     * Either way the routing is stopped after.
     */
    bool Rebuild( PNS::ROUTER* aRouter, PNS_KICAD_IFACE_BASE& aIface, BOARD* aBoard,
                  wxString& aWhy );

    /// A digest of copper: every track's and via's net, layers and geometry, sorted.
    static std::string CopperDigest( const std::vector<BOARD_ITEM*>& aItems );

    std::vector<BOARD_ITEM*> Copper() const;

    // ---- Changes on the board ----

    /**
     * The braid's pads as aBoard has them now, in words: each start and destination pad's net
     * and position.  Differs from what the copper was built for after a pin swap, a pad deleted,
     * or a footprint moved.
     */
    std::string PadSignature( BOARD* aBoard ) const;

    /// The pads changed since the copper was built, and not since the last try that failed.
    bool PadsChanged( BOARD* aBoard ) const;

    /// Remember a try at aSignature that could not be built, so the same change is not tried
    /// again on every commit.
    void SetTried( const std::string& aSignature ) { m_triedSignature = aSignature; }

    // ---- Status ----

    /// Empty when the copper is the definition's; else why it needs attention.
    const wxString& Attention() const { return m_attention; }
    bool            NeedsAttention() const { return !m_attention.IsEmpty(); }
    void            SetAttention( const wxString& aWhy ) { m_attention = aWhy; }

    /// "OK" or "Needs attention: why".
    wxString GetStatusText() const;

    /// The definition and status as JSON (what the board file keeps), and back.
    std::string ToJson() const;
    bool        FromJson( const std::string& aJson );

protected:
    void swapData( BOARD_ITEM* aImage ) override;

private:
    void transformSpine( const std::function<void( VECTOR2I& )>& aTransform );

    /// The pads the copper was built for: start pads, then destinations.
    std::vector<PAD_REF> builtPads() const;

    std::vector<PAD_REF>                                m_startPads;
    PCB_LAYER_ID                                        m_front = F_Cu;
    PCB_LAYER_ID                                        m_other = B_Cu;
    std::optional<PCB_LAYER_ID>                         m_otherChosen;
    VIATYPE                                             m_viaType = VIATYPE::THROUGH;
    std::string                                         m_settings;    ///< JSON

    struct EDITS
    {
        std::vector<VECTOR2I>                             m_spine;
        std::vector<double>                               m_nudges;
        std::optional<std::vector<std::vector<wxString>>> m_groups;
        std::map<wxString, double>                        m_peelNudges;
        std::set<wxString>                                m_peelToEnd;
        std::optional<double>                             m_layerChange;
        std::vector<std::pair<VECTOR2I, int>>             m_detours;
    };

    EDITS                                               m_edits;

    // What was built
    std::vector<wxString>                               m_builtNets;
    std::vector<wxString>                               m_connectedNets;
    std::vector<PAD_REF>                                m_dests;
    std::string                                         m_builtSignature;
    std::string                                         m_triedSignature;
    wxString                                            m_attention;

    // An Update's new copper, until EditFinish() puts it in place
    std::vector<BOARD_ITEM*>                            m_pending;
    bool                                                m_pendingValid = false;
};

#endif // PCB_BRAID_H
