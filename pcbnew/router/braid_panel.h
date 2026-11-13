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

#ifndef BRAID_PANEL_H
#define BRAID_PANEL_H

#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <wx/event.h>
#include <wx/panel.h>
#include <wx/scrolwin.h>
#include <wx/timer.h>

#include <eda_units.h>

class EDA_DRAW_FRAME;
class wxButton;
class wxCheckBox;
class wxChoice;
class wxSlider;
class wxSpinCtrlDouble;
class wxSpinDoubleEvent;
class wxStaticText;
class wxTextCtrl;
class UNIT_BINDER;

namespace PNS
{
class BRAID_PLACER;
}

/**
 * One parameter of the braid panel: how it is shown and how it reaches the placer.  Values are
 * in the units shown (mm, degrees, 0/1, a PNS layer).  The panel is built from BraidParams(), so
 * a parameter is a few lines there.
 */
struct BRAID_PARAM
{
    enum class KIND
    {
        LENGTH,     ///< A number in mm, typed or stepped.
        COUNT,      ///< A whole number, typed or stepped.
        SLIDER,     ///< A number on a slider between two words.
        CHECK,      ///< On or off.
        LAYER,      ///< A copper layer of the board but the bundle's front layer.
        CHOICE,     ///< One of m_choices; the value is its index.
        DISABLED    ///< Shown, not yet adjustable: m_note says why.
    };

    const char* m_key;      ///< Stable name: the change event's, the trace's.
    wxString    m_name;     ///< What the user reads.
    wxString    m_unit;     ///< "mm", "deg"; empty for none.
    KIND        m_kind;
    double      m_min;      ///< The control's range (the rules' floor may raise m_min).
    double      m_max;
    double      m_step;
    double      m_default;  ///< What reset sends: for lengths 0 is "from the rules".
    wxString    m_defaultText;  ///< The default in words, for the reset button's tooltip.
    wxString    m_lowWord;  ///< SLIDER: the m_min end, "gentle".
    wxString    m_highWord; ///< SLIDER: the m_max end, "sharp".
    wxString    m_note;     ///< DISABLED: why; else a tooltip.

    /// The value in use.
    std::function<double( const PNS::BRAID_PLACER& )>  m_get;

    /// The rules' floor (shown beside the control and the least it takes); null for none.
    std::function<double( const PNS::BRAID_PLACER& )>  m_floor;

    /// Ask for aValue (m_default resets); true when it changed something.
    std::function<bool( PNS::BRAID_PLACER&, double )>  m_set;

    /// CHOICE: the words of each choice, in value order.
    std::vector<wxString> m_choices = {};
};

/// The braid panel's parameters, in the order shown.
const std::vector<BRAID_PARAM>& BraidParams();

/**
 * Whether the panel shows aParam.  It shows what changes the look of the bundle and how it is
 * drawn: the spacing and track, the curves and arcs, the crossings, the other layer and a
 * change to it, the fans' shape, the via fan, the nets leaving along the way.  The engine's
 * tuning (the rules' via, commit and via-type policies, pad-entry search counts and fallbacks,
 * the row-alongside detection, reach) is hidden: it keeps its value, is saved with the project
 * (board.braid) and works as before.  aShowAll (the advanced config's RouteShowAllOptions)
 * shows every parameter.
 */
bool BraidParamShown( const BRAID_PARAM& aParam, bool aShowAll );

/**
 * The step of a length (the arrow keys on it) in aUnits, in internal units: the parameter's
 * own step in mm (aStepMm); in mils or inches a round step there, whole mils, or half a mil
 * for a fine one, a thousandth or half a thousandth of an inch.
 */
long long BraidLengthStep( EDA_UNITS aUnits, double aStepMm );

/// A control of the braid panel moved: what it asks of the bundle.
struct BRAID_PANEL_CHANGE
{
    enum class PHASE
    {
        SET,    ///< Ask for m_value: one edit step unless between BEGIN and END.
        RESET,  ///< Back to the parameter's default: one edit step.
        BEGIN,  ///< A run of SETs starts (a slider drag, typing): one edit step until END.
        END     ///< The run is over.
    };

    int    m_param = -1;   ///< Index into BraidParams().
    PHASE  m_phase = PHASE::SET;
    double m_value = 0.0;
};


/**
 * What the router tool does with a panel change, apart from the tool (so it is tested without a
 * frame): the parameter set on the bundle, which rebuilds it, and a run of changes (a slider
 * drag, typing) kept as one edit step.
 */
class BRAID_PANEL_APPLY
{
public:
    struct OUTCOME
    {
        bool m_changed = false;   ///< The bundle changed (it was rebuilt).
        bool m_redraw = false;    ///< The preview must be redrawn.
        bool m_count = false;     ///< A change is complete: count its collisions.
    };

    /// Apply aChange to aPlacer (a valid parameter; the caller checks).
    OUTCOME Apply( PNS::BRAID_PLACER& aPlacer, const BRAID_PANEL_CHANGE& aChange );

    /// A run's edit step is open.
    bool StepOpen() const { return m_step; }

    /// Something else happened on the board: the run's step ends here.  True when recorded.
    bool EndStep( PNS::BRAID_PLACER* aPlacer );

    /// The bundle is gone: no step open.
    void Forget() { m_step = false; }

private:
    bool m_step = false;
};


/**
 * How a panel change reaches the bundle.  The router tool changes the placer in its own event
 * loop only; a tool event posted with PostAction() waits in the tool manager's queue until the
 * next event is dispatched (a mouse move over the canvas), so the bundle did not follow the
 * panel until the board was touched.  The change is run at once instead: dispatched to the tool
 * waiting for events (which resumes it, in its coroutine, with the change), then the canvas is
 * repainted.  A change sent from inside the tool itself (a run ended as the panel is hidden) is
 * queued, and taken when the tool next waits.
 */
struct BRAID_PANEL_LINK
{
    std::function<bool()>                           m_toolWaiting;   ///< The tool waits.
    std::function<void( const BRAID_PANEL_CHANGE& )> m_runNow;        ///< Dispatch it now.
    std::function<void( const BRAID_PANEL_CHANGE& )> m_post;          ///< Queue it.
    std::function<void()>                           m_refresh;       ///< Repaint the canvas.

    void Deliver( const BRAID_PANEL_CHANGE& aChange ) const;
};


/**
 * The braid router's settings panel: a pane of the board editor's frame (an AUI pane, in the
 * Properties pane's place while Route Braid is active), its parameters in collapsible groups,
 * scrolled when taller than the pane.  Its controls change the live bundle as they move,
 * through the router tool (BRAID_PANEL_LINK).
 *
 * It never keeps the keyboard from the canvas for long: focus goes back to the canvas after a
 * click on a check box, a choice or a reset, and keys pressed while it has the focus (but for
 * typing into a number) are passed on to the canvas.  While a slider is dragged or a number
 * stepped the focus stays with the control.
 */
class BRAID_PANEL : public wxPanel
{
public:
    using HANDLER = std::function<void( const BRAID_PANEL_CHANGE& )>;

    BRAID_PANEL( wxWindow* aParent, EDA_DRAW_FRAME* aFrame );
    ~BRAID_PANEL() override;

    /// Where the changes go (the router tool); none drops them.
    void SetHandler( HANDLER aHandler ) { m_handler = std::move( aHandler ); }

    /// End a run of changes open (the panel is hidden, the bundle gone).
    void EndRun() { endRun(); }

    /// The layers the LAYER control offers: PNS layer and name, the front layer left out.
    using LAYER_LIST = std::vector<std::pair<int, wxString>>;

    /**
     * Show what aPlacer has: every value, the rules' floors, the via type.  Null disables the
     * controls (no bundle in hand).  Cheap when nothing changed.
     */
    void Sync( const PNS::BRAID_PLACER* aPlacer, const LAYER_LIST& aLayers );

private:
    struct ROW
    {
        ROW();
        ROW( ROW&& );
        ~ROW();

        wxSpinCtrlDouble* m_spin = nullptr;    ///< COUNT.
        wxTextCtrl*       m_text = nullptr;    ///< LENGTH, in the frame's units (m_binder).
        std::unique_ptr<UNIT_BINDER> m_binder; ///< LENGTH: the frame's units, typed units.
        double            m_floorMm = 0.0;     ///< The rules' floor last shown, in mm.
        wxSlider*         m_slider = nullptr;
        wxCheckBox*       m_check = nullptr;
        wxChoice*         m_choice = nullptr;
        wxStaticText*     m_value = nullptr;   ///< The value with its unit, where the control
                                               ///< does not show it.
        wxStaticText*     m_floor = nullptr;
        wxButton*         m_reset = nullptr;
        std::vector<int>  m_layers;            ///< LAYER: the choice's PNS layers.
    };

    void build();
    void send( int aParam, BRAID_PANEL_CHANGE::PHASE aPhase, double aValue = 0.0 );

    /// A value from a control that may come in runs (a drag, typing): one edit step per run.
    void sendInRun( int aParam, double aValue );
    void endRun();

    /// Give the keyboard back to the canvas (unless the user is typing into a number).
    void giveBackFocus( bool aEvenFromText = false );

    /// The groups opened or closed, or labels grew: the scrolled area follows.
    void relayout();

    /// The frame's units changed (or at first): floors and reset tips in them.
    void relabel();

    /// A length typed (Enter, or the focus left it) or stepped: sent when it changed.
    void sendLength( int aParam, bool aInRun );

    /// The row whose control (or a part of it) aWindow is, or -1.
    int rowOf( wxWindow* aWindow ) const;

    void onUnitsChanged( wxCommandEvent& aEvent );

    void onCharHook( wxKeyEvent& aEvent );
    void onRunTimer( wxTimerEvent& aEvent );

    EDA_DRAW_FRAME*         m_frame;
    HANDLER                 m_handler;
    wxScrolledWindow*       m_scroll;
    std::vector<ROW>        m_rows;
    wxStaticText*           m_viaType;
    wxTimer                 m_runTimer;
    int                     m_runParam;      ///< The parameter of the run open, or -1.
    bool                    m_syncing;       ///< Setting controls from the placer: no events.
    std::vector<double>     m_shown;         ///< The values last synced, per parameter.
};

#endif // BRAID_PANEL_H
