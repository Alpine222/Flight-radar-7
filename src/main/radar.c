#include "radar.h"
#include "main.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static lv_obj_t *radarObject = NULL;

static float radarCenterLat = 12.9716f;
static float radarCenterLon = 77.5946f;
static float radarRadiusKm = 100.0f;

static float sweepAngle = 0.0f;

bool showAircraftLabels = true;

char selectedIcao24[16] = "";

int selectedAircraft = -1;

void Radar_ReconcileSelection(void)
{
    if (gAircraftCount <= 0)
    {
        selectedAircraft = -1;
        selectedIcao24[0] = '\0';
        return;
    }

    // First aircraft ever loaded
    if (selectedIcao24[0] == '\0')
    {
        selectedAircraft = 0;

        strcpy(
            selectedIcao24,
            gAircraft[0].icao24);

        return;
    }

    // Try to find previously selected aircraft
    for (int i = 0; i < gAircraftCount; i++)
    {
        if (strcmp(
                gAircraft[i].icao24,
                selectedIcao24) == 0)
        {
            selectedAircraft = i;
            return;
        }
    }

    // Previously selected aircraft disappeared
    selectedAircraft = 0;

    strcpy(
        selectedIcao24,
        gAircraft[0].icao24);

    UpdateSelectedAircraftUI();
}

Aircraft *Radar_GetSelectedAircraft(void)
{
    if (selectedAircraft < 0 ||
        selectedAircraft >= gAircraftCount)
    {
        return NULL;
    }

    return &gAircraft[selectedAircraft];
}

void Radar_PredictAircraft(void)
{
    for (int i = 0;
         i < gAircraftCount;
         i++)
    {
        Aircraft *a =
            &gAircraft[i];

        if (!a->valid)
            continue;

        uint32_t now =
            xTaskGetTickCount() *
            portTICK_PERIOD_MS;

        float dt =
            (now - a->lastUpdateMs) /
            1000.0f;

        a->lastUpdateMs = now;

        float speedKmh =
            a->velocity * 3.6f;

        float distanceKm =
            speedKmh * dt / 3600.0f;

        float headingRad =
            a->heading *
            0.0174532925f;

        float northKm =
            cosf(headingRad) *
            distanceKm;

        float eastKm =
            sinf(headingRad) *
            distanceKm;

        a->predictedLat +=
            northKm / 111.0f;

        float lonScale =
            111.0f *
            cosf(
                a->predictedLat *
                0.0174532925f);

        if (lonScale > 0.001f)
        {
            a->predictedLon +=
                eastKm / lonScale;
        }
    }
}

void Radar_SweepTick(void)
{
    sweepAngle += 3.0f;

    if (sweepAngle >= 360.0f)
    {
        sweepAngle -= 360.0f;
    }

    if (radarObject)
    {
        lv_obj_invalidate(
            radarObject);
    }
}

static bool AircraftToRadar(
    Aircraft *a,
    int radiusPixels,
    int *x,
    int *y)
{
    float dx =
        a->predictedLon -
        radarCenterLon;

    float dy =
        a->predictedLat -
        radarCenterLat;

    float kmPerDegLat =
        111.0f;

    float kmPerDegLon =
        111.0f *
        cosf(
            radarCenterLat *
            3.14159265f /
            180.0f);

    float eastKm =
        dx * kmPerDegLon;

    float northKm =
        dy * kmPerDegLat;

    float distance =
        sqrtf(
            eastKm * eastKm +
            northKm * northKm);

    if (distance > radarRadiusKm)
    {
        return false;
    }

    *x =
        (int)((eastKm / radarRadiusKm) *
              radiusPixels);

    *y =
        (int)((-northKm / radarRadiusKm) *
              radiusPixels);

    return true;
}

// ---- Aircraft icons by size/type ------------------------------------------
//
// OpenSky category numbers (ADS-B emitter category):
//   2 Light, 3 Small, 4 Large, 5 High-vortex large (e.g. B757), 6 Heavy,
//   7 High performance, 8 Rotorcraft, 9 Glider, 10 Balloon/airship,
//   11 Parachutist, 12 Ultralight, 14 UAV/drone, 0/1 = not reported

typedef enum
{
    ICON_UNKNOWN,
    ICON_LIGHT,
    ICON_AIRLINER,
    ICON_HEAVY,
    ICON_FAST,
    ICON_HELI,
    ICON_GLIDER,
    ICON_DRONE
} IconKind;

__attribute__((unused)) static IconKind IconForCategory(int category)
{
    switch (category)
    {
    case 2:
    case 3:
        return ICON_LIGHT;
    case 4:
    case 5:
        return ICON_AIRLINER;
    case 6:
        return ICON_HEAVY;
    case 7:
        return ICON_FAST;
    case 8:
        return ICON_HELI;
    case 9:
    case 10:
    case 11:
    case 12:
        return ICON_GLIDER;
    case 14:
        return ICON_DRONE;
    default:
        return ICON_UNKNOWN;
    }
}

static lv_color_t ColorForIcon(IconKind k)
{
    switch (k)
    {
    case ICON_LIGHT:
        return lv_palette_main(LV_PALETTE_CYAN);
    case ICON_AIRLINER:
        return lv_color_white();
    case ICON_HEAVY:
        return lv_palette_main(LV_PALETTE_ORANGE);
    case ICON_FAST:
        return lv_palette_main(LV_PALETTE_RED);
    case ICON_HELI:
        return lv_palette_main(LV_PALETTE_PURPLE);
    case ICON_GLIDER:
        return lv_palette_lighten(LV_PALETTE_BLUE, 2);
    case ICON_DRONE:
        return lv_palette_main(LV_PALETTE_PINK);
    default:
        return lv_palette_main(LV_PALETTE_GREY);
    }
}

// Rotates a point given in plane coordinates (fwd = toward the nose,
// right = toward the right wing) to screen coordinates for a heading.
static lv_point_t PlanePoint(int x, int y, float h, float fwd, float right)
{
    float s = sinf(h);
    float c = cosf(h);
    lv_point_t p;
    p.x = x + (lv_coord_t)lroundf(s * fwd + c * right);
    p.y = y + (lv_coord_t)lroundf(-c * fwd + s * right);
    return p;
}

static void PlaneLine(lv_draw_ctx_t *draw_ctx, const lv_draw_line_dsc_t *d,
                      int x, int y, float h,
                      float f1, float r1, float f2, float r2)
{
    lv_point_t a = PlanePoint(x, y, h, f1, r1);
    lv_point_t b = PlanePoint(x, y, h, f2, r2);
    lv_draw_line(draw_ctx, d, &a, &b);
}

static void DrawAircraft(
    lv_draw_ctx_t *draw_ctx,
    int x,
    int y,
    float heading,
    int category,
    bool selected,
    lv_opa_t opa)
{
    float h = heading * 0.0174532925f;
    // Every aircraft uses the same jet icon
    (void)category;
    IconKind kind = ICON_AIRLINER;

    float size;
    switch (kind)
    {
    case ICON_HEAVY:
        size = 11;
        break;
    case ICON_AIRLINER:
    case ICON_FAST:
        size = 9;
        break;
    case ICON_HELI:
        size = 8;
        break;
    default:
        size = 6;
        break;
    }
    if (selected)
        size += 2;

    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = selected ? lv_palette_main(LV_PALETTE_YELLOW) : ColorForIcon(kind);
    d.width = (kind == ICON_HEAVY || selected) ? 3 : 2;
    d.round_start = 1;
    d.round_end = 1;
    d.opa = opa;

    float s = size;

    switch (kind)
    {
    case ICON_AIRLINER:
    case ICON_HEAVY:
        // Swept-wing jet: fuselage, swept wings, tail
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -s, 0);
        PlaneLine(draw_ctx, &d, x, y, h, 0.25f * s, 0, -0.25f * s, -s);
        PlaneLine(draw_ctx, &d, x, y, h, 0.25f * s, 0, -0.25f * s, s);
        PlaneLine(draw_ctx, &d, x, y, h, -0.75f * s, 0, -s, -0.4f * s);
        PlaneLine(draw_ctx, &d, x, y, h, -0.75f * s, 0, -s, 0.4f * s);
        break;

    case ICON_FAST:
        // Delta / arrowhead
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -s, -0.7f * s);
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -s, 0.7f * s);
        PlaneLine(draw_ctx, &d, x, y, h, -s, -0.7f * s, -s, 0.7f * s);
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -s, 0);
        break;

    case ICON_LIGHT:
    case ICON_GLIDER:
    {
        // Small prop plane: straight wings (gliders get extra-long wings)
        float span = (kind == ICON_GLIDER) ? 1.6f * s : s;
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -s, 0);
        PlaneLine(draw_ctx, &d, x, y, h, 0.3f * s, -span, 0.3f * s, span);
        PlaneLine(draw_ctx, &d, x, y, h, -s, -0.4f * s, -s, 0.4f * s);
        break;
    }

    case ICON_HELI:
    {
        // Helicopter: rotor X, small body circle, tail boom
        PlaneLine(draw_ctx, &d, x, y, h, 0.7f * s, -0.7f * s, -0.7f * s, 0.7f * s);
        PlaneLine(draw_ctx, &d, x, y, h, 0.7f * s, 0.7f * s, -0.7f * s, -0.7f * s);
        PlaneLine(draw_ctx, &d, x, y, h, 0, 0, -1.3f * s, 0);

        lv_draw_arc_dsc_t body;
        lv_draw_arc_dsc_init(&body);
        body.color = d.color;
        body.width = 2;
        body.opa = opa;
        lv_point_t c = {.x = x, .y = y};
        lv_draw_arc(draw_ctx, &body, &c, (uint16_t)(0.35f * s + 1), 0, 360);
        break;
    }

    case ICON_DRONE:
        // Diamond
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, 0, s);
        PlaneLine(draw_ctx, &d, x, y, h, 0, s, -s, 0);
        PlaneLine(draw_ctx, &d, x, y, h, -s, 0, 0, -s);
        PlaneLine(draw_ctx, &d, x, y, h, 0, -s, s, 0);
        break;

    default:
        // Unknown: the original simple triangle
        PlaneLine(draw_ctx, &d, x, y, h, s, 0, -0.8f * s, -0.6f * s);
        PlaneLine(draw_ctx, &d, x, y, h, -0.8f * s, -0.6f * s, -0.8f * s, 0.6f * s);
        PlaneLine(draw_ctx, &d, x, y, h, -0.8f * s, 0.6f * s, s, 0);
        break;
    }

    if (selected)
    {
        // Pulsing ring: grows and fades about once per second
        float phase = (float)(lv_tick_get() % 1000) / 1000.0f;
        lv_draw_arc_dsc_t ring;
        lv_draw_arc_dsc_init(&ring);
        ring.color = d.color;
        ring.width = 2;
        ring.opa = (lv_opa_t)(255 - phase * 200);
        lv_point_t center = {.x = x, .y = y};
        lv_draw_arc(draw_ctx, &ring, &center, (uint16_t)(size + 5 + phase * 10), 0, 360);

        // Steady inner ring so the selection is always visible
        ring.opa = LV_OPA_80;
        lv_draw_arc(draw_ctx, &ring, &center, (uint16_t)(size + 5), 0, 360);
    }
}

// ---- Scope drawing helpers ----------------------------------------------

#define DEG2RAD 0.0174532925f

// Screen angle convention: 0 = east (3 o'clock), increasing clockwise.
// Compass bearing b (0 = north) maps to screen angle b - 90.
static lv_point_t ScopePoint(int cx, int cy, float screenDeg, float r)
{
    float a = screenDeg * DEG2RAD;
    lv_point_t p = {
        .x = (lv_coord_t)lroundf(cx + cosf(a) * r),
        .y = (lv_coord_t)lroundf(cy + sinf(a) * r)};
    return p;
}

static void DrawTextCentered(lv_draw_ctx_t *draw_ctx, lv_point_t at,
                             const char *text, lv_color_t color, lv_opa_t opa)
{
    lv_draw_label_dsc_t label;
    lv_draw_label_dsc_init(&label);
    label.color = color;
    label.opa = opa;
    label.font = &lv_font_montserrat_12;
    label.align = LV_TEXT_ALIGN_CENTER;

    lv_area_t a = {
        .x1 = at.x - 24,
        .y1 = at.y - 7,
        .x2 = at.x + 24,
        .y2 = at.y + 8};
    lv_draw_label(draw_ctx, &label, &a, text, NULL);
}

// 1. Phosphor sweep: a fading green wedge behind a bright leading edge
static void DrawSweep(lv_draw_ctx_t *draw_ctx, int cx, int cy, int radius)
{
    const int SEGMENTS = 20;
    const float SEG_DEG = 2.0f; // 40 degree trail in total

    lv_draw_rect_dsc_t wedge;
    lv_draw_rect_dsc_init(&wedge);
    wedge.bg_color = lv_palette_main(LV_PALETTE_GREEN);
    wedge.border_width = 0;

    lv_point_t c = {.x = cx, .y = cy};

    for (int i = 0; i < SEGMENTS; i++)
    {
        float a1 = sweepAngle - i * SEG_DEG;
        float a2 = a1 - SEG_DEG - 0.5f; // slight overlap hides seams

        lv_point_t pts[3] = {
            c,
            ScopePoint(cx, cy, a1, radius),
            ScopePoint(cx, cy, a2, radius)};

        wedge.bg_opa = (lv_opa_t)(110 * (SEGMENTS - i) / SEGMENTS);
        lv_draw_polygon(draw_ctx, &wedge, pts, 3);
    }

    lv_draw_line_dsc_t edge;
    lv_draw_line_dsc_init(&edge);
    edge.color = lv_palette_lighten(LV_PALETTE_GREEN, 3);
    edge.width = 2;
    edge.opa = LV_OPA_COVER;
    lv_point_t tip = ScopePoint(cx, cy, sweepAngle, radius);
    lv_draw_line(draw_ctx, &edge, &c, &tip);
}

// 3. Compass ring: ticks every 10 degrees, N/E/S/W and degree labels
static void DrawCompass(lv_draw_ctx_t *draw_ctx, int cx, int cy, int radius)
{
    lv_color_t green = lv_palette_main(LV_PALETTE_GREEN);

    lv_draw_line_dsc_t tick;
    lv_draw_line_dsc_init(&tick);
    tick.color = green;

    for (int b = 0; b < 360; b += 10)
    {
        bool major = (b % 30) == 0;
        tick.width = major ? 2 : 1;
        tick.opa = major ? LV_OPA_COVER : LV_OPA_60;

        float a = b - 90.0f;
        lv_point_t p1 = ScopePoint(cx, cy, a, radius);
        lv_point_t p2 = ScopePoint(cx, cy, a, radius - (major ? 9 : 5));
        lv_draw_line(draw_ctx, &tick, &p1, &p2);

        if (major)
        {
            char txt[8];
            lv_opa_t opa = LV_OPA_70;
            lv_color_t col = green;
            switch (b)
            {
            case 0:   strcpy(txt, "N"); opa = LV_OPA_COVER; col = lv_palette_lighten(LV_PALETTE_GREEN, 3); break;
            case 90:  strcpy(txt, "E"); opa = LV_OPA_COVER; break;
            case 180: strcpy(txt, "S"); opa = LV_OPA_COVER; break;
            case 270: strcpy(txt, "W"); opa = LV_OPA_COVER; break;
            default:  snprintf(txt, sizeof(txt), "%03d", b); break;
            }
            DrawTextCentered(draw_ctx, ScopePoint(cx, cy, a, radius - 20), txt, col, opa);
        }
    }
}

// 4. Distance labels on the range rings (placed toward the south-east)
static void DrawRangeLabels(lv_draw_ctx_t *draw_ctx, int cx, int cy, int radius)
{
    lv_color_t green = lv_palette_main(LV_PALETTE_GREEN);
    float bearing = 135.0f - 90.0f;

    for (int i = 1; i <= 3; i++)
    {
        float r = radius * i / 3.0f;
        float miles = radarRadiusKm * 0.621371f * i / 3.0f;
        char txt[16];
        snprintf(txt, sizeof(txt), "%.0f mi", miles);

        // Just inside the ring, nudged off the ring line
        lv_point_t p = ScopePoint(cx, cy, bearing, r - 14);
        DrawTextCentered(draw_ctx, p, txt, green, LV_OPA_80);
    }
}

// 6. Home marker at the radar centre
static void DrawHome(lv_draw_ctx_t *draw_ctx, int cx, int cy)
{
    lv_draw_line_dsc_t l;
    lv_draw_line_dsc_init(&l);
    l.color = lv_palette_lighten(LV_PALETTE_GREEN, 3);
    l.width = 2;

    lv_point_t a = {.x = cx - 6, .y = cy}, b = {.x = cx + 6, .y = cy};
    lv_point_t c = {.x = cx, .y = cy - 6}, d = {.x = cx, .y = cy + 6};
    lv_draw_line(draw_ctx, &l, &a, &b);
    lv_draw_line(draw_ctx, &l, &c, &d);

    lv_draw_arc_dsc_t ring;
    lv_draw_arc_dsc_init(&ring);
    ring.color = l.color;
    ring.width = 1;
    lv_point_t ctr = {.x = cx, .y = cy};
    lv_draw_arc(draw_ctx, &ring, &ctr, 3, 0, 360);
}

// 2. Blip brightness: full when the sweep has just passed, fading until
//    the next pass (like the phosphor on an old radar tube)
static lv_opa_t BlipOpacity(int px, int py)
{
    float bearing = atan2f((float)py, (float)px) / DEG2RAD; // screen angle
    float since = sweepAngle - bearing;
    while (since < 0)
        since += 360.0f;
    while (since >= 360.0f)
        since -= 360.0f;

    const float MIN_OPA = 70.0f;
    return (lv_opa_t)(255.0f - since * (255.0f - MIN_OPA) / 360.0f);
}

static void radar_draw_cb(
    lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target(e);
    lv_draw_ctx_t *draw_ctx = lv_event_get_draw_ctx(e);

    lv_area_t area;
    lv_obj_get_content_coords(obj, &area);

    int width = area.x2 - area.x1;
    int height = area.y2 - area.y1;
    int cx = area.x1 + width / 2;
    int cy = area.y1 + height / 2;
    int radius = LV_MIN(width, height) / 2;

    // Sweep first so rings, labels and planes draw on top of it
    DrawSweep(draw_ctx, cx, cy, radius);

    // Range rings
    lv_draw_arc_dsc_t arc;
    lv_draw_arc_dsc_init(&arc);
    arc.color = lv_palette_main(LV_PALETTE_GREEN);
    lv_point_t center = {.x = cx, .y = cy};

    arc.width = 2;
    arc.opa = LV_OPA_COVER;
    lv_draw_arc(draw_ctx, &arc, &center, radius, 0, 360);

    arc.width = 1;
    arc.opa = LV_OPA_70;
    lv_draw_arc(draw_ctx, &arc, &center, radius * 2 / 3, 0, 360);
    lv_draw_arc(draw_ctx, &arc, &center, radius / 3, 0, 360);

    DrawCompass(draw_ctx, cx, cy, radius);
    DrawRangeLabels(draw_ctx, cx, cy, radius);
    DrawHome(draw_ctx, cx, cy);

    for (int i = 0; i < gAircraftCount; i++)
    {
        Aircraft *a = &gAircraft[i];
        if (!a->valid)
            continue;

        int px;
        int py;
        if (!AircraftToRadar(a, radius, &px, &py))
            continue;

        bool selected = (i == selectedAircraft);
        lv_opa_t opa = selected ? LV_OPA_COVER : BlipOpacity(px, py);

        DrawAircraft(
            draw_ctx,
            cx + px,
            cy + py,
            a->heading,
            a->category,
            selected,
            opa);

        if (showAircraftLabels && strlen(a->callsign) > 0)
        {
            lv_draw_label_dsc_t label;
            lv_draw_label_dsc_init(&label);
            label.color = lv_palette_main(LV_PALETTE_GREEN);
            label.opa = opa;
            label.font = &lv_font_montserrat_12;

            lv_area_t txt_area = {
                .x1 = cx + px + 12,
                .y1 = cy + py - 8,
                .x2 = cx + px + 90,
                .y2 = cy + py + 8};

            lv_draw_label(draw_ctx, &label, &txt_area, a->callsign, NULL);
        }
    }
}

void Radar_AttachToObject(
    lv_obj_t *obj)
{
    radarObject = obj;

    lv_obj_add_event_cb(
        radarObject,
        radar_draw_cb,
        LV_EVENT_DRAW_MAIN,
        NULL);
}

void Radar_SetCenter(
    float lat,
    float lon,
    float radiusKm)
{
    radarCenterLat = lat;
    radarCenterLon = lon;
    radarRadiusKm = radiusKm;
}

void Radar_Refresh(void)
{
    if (radarObject)
    {
        lv_obj_invalidate(
            radarObject);
    }
}