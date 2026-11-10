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

#ifndef BRAID_QA_SVG_H
#define BRAID_QA_SVG_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <board.h>
#include <footprint.h>
#include <lset.h>
#include <pad.h>
#include <pcb_track.h>
#include <geometry/seg.h>
#include <geometry/shape_line_chain.h>
#include <geometry/shape_poly_set.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include <router/pns_braid_bundle.h>

#include "braid_qa_shapes.h"


/**
 * Pictures of the braid router's test cases.  When BRAID_QA_SVG_DIR is set, each case writes
 * one SVG there: plain SVG text, millimetres as user units, so every stroke is at true scale;
 * the picture is scaled to fit with a few millimetres of margin.
 *
 * Colours: F.Cu red, B.Cu blue, In1.Cu olive, In2.Cu orange (LayerColor()), vias gold rings,
 * pads green, the spine a thin black dash, obstacle copper grey (F.Cu darker, B.Cu lighter,
 * inner layers tinted their own colour), blocked spans as translucent bands along the bundle
 * (pink front layer, light blue other layer), underpasses outlined purple, problems black hatch.
 * The legend names the layers the bundle is on.
 */
namespace BRAID_QA
{

class SVG
{
public:
    explicit SVG( const std::string& aName ) :
            m_name( aName ),
            m_min( std::numeric_limits<double>::max(), std::numeric_limits<double>::max() ),
            m_max( std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest() )
    {
    }

    static const char* Dir()
    {
        const char* dir = std::getenv( "BRAID_QA_SVG_DIR" );
        return ( dir && *dir ) ? dir : nullptr;
    }

    static bool Enabled() { return Dir() != nullptr; }

    /// Grow the picture to hold aP (IU) without drawing anything.
    void Include( const VECTOR2I& aP, int aRadius = 0 )
    {
        if( m_frame )
            return;

        VECTOR2D p = mm( aP );
        double   r = aRadius / 1e6;

        m_min.x = std::min( m_min.x, p.x - r );
        m_min.y = std::min( m_min.y, p.y - r );
        m_max.x = std::max( m_max.x, p.x + r );
        m_max.y = std::max( m_max.y, p.y + r );
    }

    void Polyline( const std::vector<VECTOR2I>& aPts, int aWidth, const std::string& aColor,
                   double aOpacity = 1.0, const std::string& aExtra = "", bool aGrow = true )
    {
        if( aPts.size() < 2 )
            return;

        std::ostringstream out;
        out << "<polyline fill=\"none\" stroke=\"" << aColor << "\" stroke-opacity=\"" << aOpacity
            << "\" stroke-width=\"" << aWidth / 1e6 << "\" stroke-linejoin=\"round\" "
            << ( aExtra.find( "stroke-linecap" ) == std::string::npos ? "stroke-linecap=\"round\" "
                                                                       : "" )
            << aExtra << " points=\"";

        for( const VECTOR2I& p : aPts )
        {
            VECTOR2D q = mm( p );
            out << q.x << "," << q.y << " ";

            if( aGrow )
                Include( p, aWidth / 2 );
        }

        out << "\"/>\n";
        m_body.push_back( out.str() );
    }

    void Track( const SEG& aSeg, int aWidth, const std::string& aColor, double aOpacity = 0.85 )
    {
        Polyline( { aSeg.A, aSeg.B }, aWidth, aColor, aOpacity );
    }

    void Chain( const SHAPE_LINE_CHAIN& aLine, int aWidth, const std::string& aColor,
                double aOpacity = 0.85 )
    {
        std::vector<VECTOR2I> pts;

        for( int i = 0; i < aLine.PointCount(); i++ )
            pts.push_back( aLine.CPoint( i ) );

        Polyline( pts, aWidth, aColor, aOpacity );
    }

    void Circle( const VECTOR2I& aPos, int aDiameter, const std::string& aFill,
                 double aOpacity = 1.0, const std::string& aStroke = "none", int aStrokeWidth = 0,
                 bool aGrow = true )
    {
        VECTOR2D p = mm( aPos );
        std::ostringstream out;
        out << "<circle cx=\"" << p.x << "\" cy=\"" << p.y << "\" r=\"" << aDiameter / 2e6
            << "\" fill=\"" << aFill << "\" fill-opacity=\"" << aOpacity << "\" stroke=\""
            << aStroke << "\" stroke-width=\"" << aStrokeWidth / 1e6 << "\"/>\n";
        m_body.push_back( out.str() );

        if( aGrow )
            Include( aPos, aDiameter / 2 );
    }

    void Via( const VECTOR2I& aPos, int aDiameter, int aDrill, const std::string& aColor = "#b8860b" )
    {
        Circle( aPos, aDiameter, aColor, 0.9 );
        Circle( aPos, aDrill, "#ffffff", 1.0 );
    }

    void Polygon( const SHAPE_LINE_CHAIN& aOutline, const std::string& aFill, double aOpacity = 1.0,
                  bool aGrow = true )
    {
        if( aOutline.PointCount() < 3 )
            return;

        std::ostringstream out;
        out << "<polygon fill=\"" << aFill << "\" fill-opacity=\"" << aOpacity << "\" points=\"";

        for( int i = 0; i < aOutline.PointCount(); i++ )
        {
            VECTOR2D q = mm( aOutline.CPoint( i ) );
            out << q.x << "," << q.y << " ";

            if( aGrow )
                Include( aOutline.CPoint( i ) );
        }

        out << "\"/>\n";
        m_body.push_back( out.str() );
    }

    /// Show only aFrame (IU), whatever else was drawn.
    void Frame( const BOX2I& aFrame )
    {
        m_frame = true;
        m_min = mm( aFrame.GetOrigin() );
        m_max = mm( aFrame.GetEnd() );
    }

    /**
     * A label at aPos (IU), aSize high (IU), centred on it; on a white halo so it reads over
     * copper.  Does not grow the picture.
     */
    void Text( const VECTOR2I& aPos, const std::string& aText, int aSize,
               const std::string& aColor = "#000000", bool aBold = true )
    {
        VECTOR2D p = mm( aPos );
        double   size = aSize / 1e6;

        std::ostringstream out;
        out << "<text x=\"" << p.x << "\" y=\"" << p.y + size * 0.35 << "\" font-family=\""
            << "Helvetica, Arial, sans-serif\" font-size=\"" << size << "\" text-anchor=\"middle\""
            << ( aBold ? " font-weight=\"bold\"" : "" ) << " fill=\"" << aColor
            << "\" stroke=\"#ffffff\" stroke-width=\"" << size / 5 << "\" stroke-opacity=\"0.9\""
            << " paint-order=\"stroke\">" << escape( aText ) << "</text>\n";
        m_body.push_back( out.str() );
    }

    /// A line of text in the caption under the title.
    void Caption( const std::string& aText ) { m_caption.push_back( aText ); }

    /// Write <dir>/<name>.svg; false when BRAID_QA_SVG_DIR is not set or the file fails.
    bool Write( double aMarginMm = 3.0 ) const
    {
        const char* dir = Dir();

        if( !dir )
            return false;

        return WriteTo( std::string( dir ) + "/" + m_name + ".svg", aMarginMm );
    }

    /// Write the picture to aPath; false when nothing was drawn or the file fails.
    bool WriteTo( const std::string& aPath, double aMarginMm = 3.0 ) const
    {
        if( m_min.x > m_max.x )
            return false;

        double x0 = m_min.x - aMarginMm;
        double y0 = m_min.y - aMarginMm;
        double w = m_max.x - m_min.x + 2 * aMarginMm;
        double h = m_max.y - m_min.y + 2 * aMarginMm;

        // Room above the drawing for a title and caption, sized to the drawing; caption lines
        // wrapped to the picture's width
        double                   font = std::max( 0.35, std::min( w / 45.0, std::max( w, h ) / 70.0 ) );
        std::vector<std::string> caption = Wrapped( m_caption, w, font );
        double                   head = font * ( 2.0 + 1.3 * caption.size() );

        y0 -= head;
        h += head;

        double pxPerMm = std::clamp( 1600.0 / std::max( w, h ), 4.0, 200.0 );

        std::ofstream file( aPath );

        if( !file )
            return false;

        file << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << w * pxPerMm
             << "\" height=\"" << h * pxPerMm << "\" viewBox=\"" << x0 << " " << y0 << " " << w
             << " " << h << "\">\n";
        file << "<defs><pattern id=\"hatch\" patternUnits=\"userSpaceOnUse\" width=\"" << font
             << "\" height=\"" << font << "\" patternTransform=\"rotate(45)\"><line x1=\"0\" y1=\"0\""
             << " x2=\"0\" y2=\"" << font << "\" stroke=\"#000\" stroke-width=\"" << font / 5
             << "\"/></pattern></defs>\n";
        file << "<rect x=\"" << x0 << "\" y=\"" << y0 << "\" width=\"" << w << "\" height=\"" << h
             << "\" fill=\"#ffffff\"/>\n";

        for( const std::string& element : m_body )
            file << element;

        // The title and caption last, on white, so nothing drawn runs through them
        file << "<rect x=\"" << x0 << "\" y=\"" << y0 << "\" width=\"" << w << "\" height=\""
             << head << "\" fill=\"#ffffff\" fill-opacity=\"0.92\"/>\n";

        double ty = y0 + font * 1.3;

        file << "<text x=\"" << x0 + font << "\" y=\"" << ty << "\" font-family=\"Helvetica, Arial,"
             << " sans-serif\" font-size=\"" << font * 1.2 << "\" font-weight=\"bold\">"
             << escape( m_name ) << "</text>\n";

        for( const std::string& line : caption )
        {
            ty += font * 1.3;
            file << "<text x=\"" << x0 + font << "\" y=\"" << ty << "\" font-family=\"Helvetica,"
                 << " Arial, sans-serif\" font-size=\"" << font << "\">" << escape( line )
                 << "</text>\n";
        }

        file << "</svg>\n";
        return true;
    }

    /// A caption character's width as a share of the font size (Helvetica's widest run of text,
    /// generously): lines are wrapped so that this many fit the picture's width.
    static constexpr double CAPTION_CHAR_WIDTH = 0.6;

    /// aLines wrapped at spaces to fit aWidth (mm) in a font of aFont (mm); continuations indented.
    static std::vector<std::string> Wrapped( const std::vector<std::string>& aLines, double aWidth,
                                             double aFont )
    {
        const size_t             fit = std::max<size_t>( 20, ( aWidth - 2 * aFont )
                                                                     / ( CAPTION_CHAR_WIDTH * aFont ) );
        std::vector<std::string> out;

        for( const std::string& line : aLines )
        {
            std::string rest = line;
            std::string indent;

            while( rest.size() + indent.size() > fit )
            {
                const size_t room = fit - indent.size();
                size_t       cut = rest.rfind( ' ', room );

                if( cut == std::string::npos || cut == 0 )
                    cut = room;

                out.push_back( indent + rest.substr( 0, cut ) );
                rest = rest.substr( cut );

                while( !rest.empty() && rest.front() == ' ' )
                    rest.erase( 0, 1 );

                indent = "    ";
            }

            out.push_back( indent + rest );
        }

        return out;
    }

private:
    static VECTOR2D mm( const VECTOR2I& aP ) { return VECTOR2D( aP.x / 1e6, aP.y / 1e6 ); }

    static std::string escape( const std::string& aText )
    {
        std::string out;

        for( char c : aText )
        {
            switch( c )
            {
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '&': out += "&amp;"; break;
            default: out += c;
            }
        }

        return out;
    }

    std::string              m_name;
    bool                     m_frame = false;
    VECTOR2D                 m_min;
    VECTOR2D                 m_max;
    std::vector<std::string> m_body;
    std::vector<std::string> m_caption;
};


inline const char* FRONT_COLOR = "#d62728";
inline const char* BACK_COLOR = "#1f77b4";
inline const char* PAD_COLOR = "#2ca02c";
inline const char* OBSTACLE_FRONT = "#6e6e6e";
inline const char* OBSTACLE_BACK = "#b4b4b4";


/// A copper layer's colour for bundle tracks: F.Cu red, B.Cu blue, inner layers their own.
inline std::string LayerColor( PCB_LAYER_ID aLayer )
{
    switch( aLayer )
    {
    case F_Cu:   return FRONT_COLOR;
    case B_Cu:   return BACK_COLOR;
    case In1_Cu: return "#bcbd22";
    case In2_Cu: return "#ff7f0e";
    case In3_Cu: return "#8c564b";
    case In4_Cu: return "#e377c2";
    default:     return "#17becf";
    }
}


/// The colour's name for a legend.
inline std::string ColorWord( const std::string& aColor )
{
    if( aColor == FRONT_COLOR ) return "red";
    if( aColor == BACK_COLOR )  return "blue";
    if( aColor == "#bcbd22" )   return "olive";
    if( aColor == "#ff7f0e" )   return "orange";
    if( aColor == "#8c564b" )   return "brown";
    if( aColor == "#e377c2" )   return "pink";
    return "teal";
}


/// Obstacle copper on a layer: greys for the outer layers, light tints for the inner ones.
inline const char* ObstacleColor( PCB_LAYER_ID aLayer )
{
    switch( aLayer )
    {
    case F_Cu:   return OBSTACLE_FRONT;
    case B_Cu:   return OBSTACLE_BACK;
    case In1_Cu: return "#d6d68f";
    case In2_Cu: return "#f7c38f";
    default:     return "#a8dbe0";
    }
}


/**
 * Every track piece's copper stroke by stroke, consecutive strokes in alternating colours (arcs
 * orange and purple, straight segments black and grey) and a dot at every joint, so the pieces
 * can be counted.  aOnly, when not empty, draws the strokes inside it only.
 */
inline void DrawStrokes( SVG& aSvg, const PNS::BRAID_BUNDLE& aBundle, int aWidth,
                         const BOX2I& aOnly = BOX2I() )
{
    static const char* const ARC_COLORS[2] = { "#ff7f0e", "#9467bd" };
    static const char* const LINE_COLORS[2] = { "#000000", "#8c8c8c" };

    const bool clip = aOnly.GetWidth() > 0;

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                continue;

            int k = 0;

            for( const STROKE& stroke : OrderedStrokes( piece.m_line ) )
            {
                if( clip && !aOnly.Intersects( BOX2I( stroke.m_seg.A ).Merge( stroke.m_seg.B ) ) )
                {
                    k++;
                    continue;
                }

                std::vector<VECTOR2I> pts;

                if( stroke.m_isArc )
                {
                    const SHAPE_LINE_CHAIN poly = stroke.m_arc.ConvertToPolyline( 200 );

                    for( int i = 0; i < poly.PointCount(); i++ )
                        pts.push_back( poly.CPoint( i ) );
                }
                else
                {
                    pts = { stroke.m_seg.A, stroke.m_seg.B };
                }

                aSvg.Polyline( pts, aWidth, stroke.m_isArc ? ARC_COLORS[k % 2] : LINE_COLORS[k % 2],
                               0.9, "stroke-linecap=\"butt\"", !clip );
                aSvg.Circle( stroke.m_seg.A, aWidth / 2, "#2ca02c", 1.0, "none", 0, !clip );
                k++;
            }
        }
    }
}


/// The band of the bundle from aS0 to aS1 along its rounded spine.
inline std::vector<VECTOR2I> bandPoints( const PNS::BRAID_BUNDLE& aBundle, double aS0, double aS1 )
{
    std::vector<VECTOR2I> pts;
    int                   steps = std::max( 1, (int) std::ceil( ( aS1 - aS0 ) / 1e5 ) );

    for( int k = 0; k <= steps; k++ )
        pts.push_back( aBundle.PointAt( aS0 + ( aS1 - aS0 ) * k / steps ) );

    return pts;
}


/**
 * Draw a bundle: blocked spans, underpasses and problems as bands under it, then the other
 * layer's tracks, the front layer's tracks, vias, the spine and the pads.  aFrontLayer and
 * aBackLayer are PNS layers; aFront and aBack the board layers they are, for colours and the
 * legend (F.Cu and B.Cu unless said).
 */
inline void DrawBundle( SVG& aSvg, const PNS::BRAID_BUNDLE& aBundle, int aFrontLayer,
                        int aBackLayer, int aTrackWidth, int aViaDiameter, int aViaDrill,
                        int aPadDiameter, PCB_LAYER_ID aFront = F_Cu, PCB_LAYER_ID aBack = B_Cu,
                        const std::string& aViaWords = "" )
{
    if( !aBundle.IsValid() )
        return;

    int band = (int) ( 2.0 * aBundle.HalfWidth() + 3.0 * aTrackWidth );

    for( const PNS::BRAID_BUNDLE::SPAN& span : aBundle.Blocked( aFrontLayer ) )
        aSvg.Polyline( bandPoints( aBundle, span.m_s0, span.m_s1 ), band, "#ff9896", 0.45,
                       "stroke-linecap=\"butt\"" );

    for( const PNS::BRAID_BUNDLE::SPAN& span : aBundle.Blocked( aBackLayer ) )
        aSvg.Polyline( bandPoints( aBundle, span.m_s0, span.m_s1 ), band, "#9ec5f0", 0.45,
                       "stroke-linecap=\"butt\"" );

    for( const PNS::BRAID_BUNDLE::SPAN& span : aBundle.Underpasses() )
    {
        std::vector<VECTOR2I> pts = bandPoints( aBundle, span.m_s0, span.m_s1 );
        aSvg.Polyline( pts, band + 2 * aTrackWidth, "#9467bd", 0.18, "stroke-linecap=\"butt\"" );
    }

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : aBundle.Problems() )
    {
        double s1 = std::max( problem.m_s1, problem.m_s0 + 1e4 );
        aSvg.Polyline( bandPoints( aBundle, problem.m_s0, s1 ), band + 4 * aTrackWidth,
                       "url(#hatch)", 0.6, "stroke-linecap=\"butt\"" );
    }

    for( int pass = 0; pass < 2; pass++ )
    {
        int               layer = pass == 0 ? aBackLayer : aFrontLayer;
        const std::string color = LayerColor( pass == 0 ? aBack : aFront );

        for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
        {
            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::TRACK && piece.m_layer == layer )
                    aSvg.Chain( piece.m_line, aTrackWidth, color, 0.85 );
            }
        }
    }

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                aSvg.Via( piece.m_pos, aViaDiameter, aViaDrill );
        }
    }

    // Nets the fans left out (milestone 8): a dashed magenta line from the lane's end to the
    // pad, as ratsnest, and a ring on the pad
    for( const PNS::BRAID_BUNDLE::FAN_GAP& gap : aBundle.FanGaps() )
    {
        aSvg.Polyline( { gap.m_lane, gap.m_pad }, std::max( 1, aTrackWidth / 3 ), "#ff00ff", 1.0,
                       "stroke-dasharray=\"" + std::to_string( aTrackWidth * 2 / 1e6 ) + " "
                               + std::to_string( aTrackWidth / 1e6 ) + "\"" );
        aSvg.Circle( gap.m_pad, 4 * aTrackWidth, "none", 1.0, "#ff00ff", aTrackWidth / 2 );
    }

    // Peel-offs: each exit numbered by where it leaves, a ring where its peel starts; a problem
    // with an exit hatched across the bundle there
    for( const PNS::BRAID_EXITS::PROBLEM& problem : aBundle.ExitProblems() )
    {
        const double s0 = std::max( 0.0, problem.m_s - 2.0 * aTrackWidth );
        const double s1 = std::min( aBundle.Length(), problem.m_s + 2.0 * aTrackWidth );

        aSvg.Polyline( bandPoints( aBundle, s0, s1 ), band + 4 * aTrackWidth, "url(#hatch)", 0.8,
                       "stroke-linecap=\"butt\"" );
    }

    for( size_t k = 0; k < aBundle.Exits().size(); k++ )
    {
        const PNS::BRAID_BUNDLE::EXIT& exit = aBundle.Exits()[k];
        const double side = exit.m_side == PNS::BRAID_EXITS::SIDE::LEFT ? -1.0 : 1.0;
        double       lo = 0.0;
        double       hi = 0.0;

        aBundle.LaneOffsets( std::max( 0.0, exit.m_s - 1.0 ), lo, hi );

        const double   edge = side < 0.0 ? lo - 3.0 * aTrackWidth : hi + 3.0 * aTrackWidth;
        const VECTOR2I at = aBundle.PointAt( exit.m_s, edge );

        aSvg.Circle( exit.m_lane, 3 * aTrackWidth, "none", 1.0,
                     exit.m_drawn ? "#2ca02c" : "#ff00ff", aTrackWidth / 3 );
        aSvg.Text( at, std::to_string( k + 1 ), 5 * aTrackWidth,
                   exit.m_drawn ? "#2ca02c" : "#ff00ff" );
    }

    std::vector<VECTOR2I> spine( aBundle.RoundedSpine() );
    aSvg.Polyline( spine, std::max( 1, aTrackWidth / 6 ), "#000000", 0.7,
                   "stroke-dasharray=\"" + std::to_string( aTrackWidth * 2 / 1e6 ) + " "
                           + std::to_string( aTrackWidth / 1e6 ) + "\"" );

    // Where the user's spine ran before each detour: a thin grey dash
    for( const PNS::BRAID_BUNDLE::DEFLECTION& d : aBundle.Deflections() )
    {
        aSvg.Polyline( { d.m_from, d.m_to }, std::max( 1, aTrackWidth / 6 ), "#7f7f7f", 0.9,
                       "stroke-dasharray=\"" + std::to_string( aTrackWidth / 1e6 ) + " "
                               + std::to_string( aTrackWidth / 1e6 ) + "\"" );
    }

    if( aPadDiameter > 0 )
    {
        for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
        {
            aSvg.Circle( run.m_startPad, aPadDiameter, PAD_COLOR, 0.8 );
            aSvg.Circle( run.m_endPad, aPadDiameter, PAD_COLOR, 0.8 );
        }
    }

    std::ostringstream caption;
    caption << aBundle.Runs().size() << " nets, " << aBundle.ViaCount() << " vias, "
            << aBundle.Windows().size() << " stages, " << aBundle.Underpasses().size()
            << " underpasses, " << aBundle.Deflections().size() << " detours, pitch "
            << aBundle.TightPitch() / 1e6 << " mm";

    if( aBundle.TightPitch() != aBundle.Pitch() )
        caption << ", " << aBundle.Pitch() / 1e6 << " mm at vias (" << aBundle.Spreads().size()
                << " spreads)";

    caption << ( aBundle.UniformPitch() ? ", one pitch throughout" : "" )
            << ( aBundle.Fits() ? "" : ", DOES NOT FIT" );
    aSvg.Caption( caption.str() );

    if( !aBundle.Deflections().empty() )
    {
        std::ostringstream line;
        line << "detours (grey dash: the spine as drawn), shift";

        for( const PNS::BRAID_BUNDLE::DEFLECTION& d : aBundle.Deflections() )
            line << " " << d.m_shift / 1e6 << " mm";

        aSvg.Caption( line.str() );
    }

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : aBundle.Problems() )
    {
        std::ostringstream line;
        line << "problem: " << PNS::BRAID_BUNDLE::ProblemName( problem.m_kind ) << " at s "
             << problem.m_s0 / 1e6 << " .. " << problem.m_s1 / 1e6 << " mm";
        aSvg.Caption( line.str() );
    }

    static const char* const HOW[] = { "left out", "straight", "shaped", "hop", "down", "walked" };

    for( size_t k = 0; k < aBundle.Exits().size(); k++ )
    {
        const PNS::BRAID_BUNDLE::EXIT& exit = aBundle.Exits()[k];
        std::ostringstream             line;

        line << "exit " << k + 1 << ": net " << exit.m_net << " "
             << PNS::BRAID_EXITS::SideName( exit.m_side ) << " at s " << exit.m_s / 1e6
             << " mm, " << ( exit.m_drawn ? HOW[(int) exit.m_how] : "left out at its exit" );
        aSvg.Caption( line.str() );
    }

    for( const PNS::BRAID_EXITS::PROBLEM& problem : aBundle.ExitProblems() )
    {
        std::ostringstream line;
        line << "exit problem: " << PNS::BRAID_EXITS::ProblemName( problem.m_kind ) << ", net "
             << problem.m_net << " at s " << problem.m_s / 1e6 << " mm (hatched)";
        aSvg.Caption( line.str() );
    }

    const std::string front = LSET::Name( aFront ).ToStdString();
    const std::string back = LSET::Name( aBack ).ToStdString();

    if( !aViaWords.empty() )
        aSvg.Caption( "layers: " + aViaWords );

    aSvg.Caption( front + " " + ColorWord( LayerColor( aFront ) ) + ", " + back + " "
                  + ColorWord( LayerColor( aBack ) )
                  + ", vias gold, pads green, obstacles grey (inner layers tinted)" );
    aSvg.Caption( "bands: pink " + front + " blocked, blue " + back
                  + " blocked, purple underpass, hatch problem" );
}

/**
 * The board's own copper on every copper layer inside aArea, grey: tracks, vias and pads.  B.Cu
 * first and lighter, then the inner layers from the bottom up, tinted, so F.Cu reads on top.
 */
inline void DrawBoardCopper( SVG& aSvg, BOARD* aBoard, const BOX2I& aArea )
{
    std::vector<PCB_LAYER_ID> layers = { B_Cu };

    for( int k = aBoard->GetCopperLayerCount() - 2; k >= 1; k-- )
        layers.push_back( static_cast<PCB_LAYER_ID>( In1_Cu + 2 * ( k - 1 ) ) );

    layers.push_back( F_Cu );

    for( PCB_LAYER_ID layer : layers )
    {
        const char* color = ObstacleColor( layer );

        for( PCB_TRACK* track : aBoard->Tracks() )
        {
            if( !track->GetBoundingBox().Intersects( aArea ) )
                continue;

            if( track->Type() == PCB_VIA_T )
            {
                if( layer == F_Cu )
                {
                    PCB_VIA* via = static_cast<PCB_VIA*>( track );
                    aSvg.Circle( via->GetPosition(), via->GetWidth( F_Cu ), OBSTACLE_FRONT, 1.0,
                                 "none", 0, false );
                    aSvg.Circle( via->GetPosition(), via->GetDrillValue(), "#ffffff", 1.0, "none",
                                 0, false );
                }

                continue;
            }

            if( track->GetLayer() != layer )
                continue;

            if( track->Type() == PCB_TRACE_T )
            {
                aSvg.Polyline( { track->GetStart(), track->GetEnd() }, track->GetWidth(), color,
                               1.0, "", false );
            }
            else
            {
                SHAPE_POLY_SET poly;
                track->TransformShapeToPolygon( poly, layer, 0, pcbIUScale.mmToIU( 0.005 ),
                                                ERROR_INSIDE );

                for( int i = 0; i < poly.OutlineCount(); i++ )
                    aSvg.Polygon( poly.COutline( i ), color, 1.0, false );
            }
        }

        for( FOOTPRINT* footprint : aBoard->Footprints() )
        {
            for( PAD* pad : footprint->Pads() )
            {
                if( !pad->IsOnLayer( layer ) || !pad->GetBoundingBox().Intersects( aArea ) )
                    continue;

                SHAPE_POLY_SET poly;
                pad->TransformShapeToPolygon( poly, layer, 0, pcbIUScale.mmToIU( 0.005 ),
                                              ERROR_INSIDE );

                for( int i = 0; i < poly.OutlineCount(); i++ )
                    aSvg.Polygon( poly.COutline( i ), color, 1.0, false );

                // A plain hole (NPTH) has no ring: outline it so it shows on white
                if( pad->HasHole() && layer == F_Cu )
                {
                    bool npth = pad->GetAttribute() == PAD_ATTRIB::NPTH;
                    aSvg.Circle( pad->GetPosition(), pad->GetDrillSize().x, "#ffffff", 1.0,
                                 npth ? "#000000" : "none", npth ? pcbIUScale.mmToIU( 0.05 ) : 0,
                                 false );
                }
            }
        }
    }
}

/**
 * A digest of everything a bundle gives: per run its net, fan styles and pieces (kind, layer,
 * every point, fan or body), the problems, the fan gaps, the detours, windows and trims.  Two
 * bundles with the same digest drew the same copper and said the same things.  FNV-1a, 64 bit,
 * over integers only, so it is the same on every platform.
 */
inline uint64_t Digest( const PNS::BRAID_BUNDLE& aBundle )
{
    uint64_t h = 1469598103934665603ULL;

    auto mix =
            [&]( int64_t aV )
            {
                for( int k = 0; k < 8; k++ )
                {
                    h ^= (uint64_t) ( ( aV >> ( 8 * k ) ) & 0xff );
                    h *= 1099511628211ULL;
                }
            };

    auto mixS = [&]( double aS ) { mix( (int64_t) std::llround( aS ) ); };

    mix( aBundle.IsValid() );
    mix( aBundle.Fits() );

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        mix( run.m_net );
        mix( (int) run.m_startFan );
        mix( (int) run.m_endFan );

        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            mix( (int) piece.m_kind );
            mix( piece.m_fan );

            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                mix( piece.m_pos.x );
                mix( piece.m_pos.y );
                continue;
            }

            mix( piece.m_layer );
            mix( piece.m_line.PointCount() );

            for( int k = 0; k < piece.m_line.PointCount(); k++ )
            {
                mix( piece.m_line.CPoint( k ).x );
                mix( piece.m_line.CPoint( k ).y );
            }
        }
    }

    for( const PNS::BRAID_BUNDLE::PROBLEM& p : aBundle.Problems() )
    {
        mix( (int) p.m_kind );
        mixS( p.m_s0 );
        mixS( p.m_s1 );
    }

    for( const PNS::BRAID_BUNDLE::FAN_GAP& g : aBundle.FanGaps() )
    {
        mix( g.m_net );
        mix( g.m_atEnd );
    }

    for( const PNS::BRAID_BUNDLE::DEFLECTION& d : aBundle.Deflections() )
    {
        mix( d.m_from.x );
        mix( d.m_from.y );
        mixS( d.m_shift );
    }

    for( const PNS::BRAID_BUNDLE::WINDOW& w : aBundle.Windows() )
    {
        mix( w.m_stage );
        mixS( w.m_s0 );
        mixS( w.m_s1 );
    }

    mixS( aBundle.TrimStart() );
    mixS( aBundle.TrimEnd() );

    // Peel-offs, only when some net leaves along the way: a bundle with none digests as before
    for( const PNS::BRAID_BUNDLE::EXIT& e : aBundle.Exits() )
    {
        mix( e.m_net );
        mix( (int) e.m_side );
        mixS( e.m_s );
        mix( e.m_drawn );
        mix( (int) e.m_how );
    }

    for( const PNS::BRAID_EXITS::PROBLEM& p : aBundle.ExitProblems() )
    {
        mix( (int) p.m_kind );
        mix( p.m_net );
        mixS( p.m_s );
    }

    return h;
}


/// What Digest() reads, as text, a line per piece: for finding where two builds differ.
inline std::string DumpText( const PNS::BRAID_BUNDLE& aBundle )
{
    std::ostringstream out;

    out << "fits " << aBundle.Fits() << " trim " << std::llround( aBundle.TrimStart() ) << " "
        << std::llround( aBundle.TrimEnd() ) << "\n";

    for( const PNS::BRAID_BUNDLE::PROBLEM& p : aBundle.Problems() )
        out << "problem " << (int) p.m_kind << " " << std::llround( p.m_s0 ) << " "
            << std::llround( p.m_s1 ) << "\n";

    for( const PNS::BRAID_BUNDLE::DEFLECTION& d : aBundle.Deflections() )
        out << "detour " << d.m_from.x << " " << d.m_from.y << " " << std::llround( d.m_shift )
            << "\n";

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        out << "run " << run.m_net << " fans " << (int) run.m_startFan << " " << (int) run.m_endFan
            << "\n";

        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                out << "  via " << piece.m_fan << " " << piece.m_pos.x << " " << piece.m_pos.y
                    << "\n";
                continue;
            }

            out << "  track " << piece.m_fan << " L" << piece.m_layer;

            for( int k = 0; k < piece.m_line.PointCount(); k++ )
                out << " " << piece.m_line.CPoint( k ).x << "," << piece.m_line.CPoint( k ).y;

            out << "\n";
        }
    }

    return out.str();
}


/// Digest() as sixteen hex digits.
inline std::string DigestText( const PNS::BRAID_BUNDLE& aBundle )
{
    char buf[24];
    snprintf( buf, sizeof( buf ), "%016llx", (unsigned long long) Digest( aBundle ) );
    return buf;
}

} // namespace BRAID_QA

#endif // BRAID_QA_SVG_H
