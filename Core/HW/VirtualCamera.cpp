// Copyright (c) 2026- PPSSPP Project.

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, version 2.0 or later versions.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License 2.0 for more details.

// A copy of the GPL 2.0 should have been included with the program.
// If not, see http://www.gnu.org/licenses/

// Official git repository and contact information can be found at
// https://github.com/hrydgard/ppsspp and http://www.ppsspp.org/.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <atomic>
#include <mutex>
#include <cstdlib>
#include <string>
#include <thread>
#include <condition_variable>
#include <chrono>

#include "Common/Data/Format/PNGLoad.h"
#include "Common/File/FileUtil.h"
#include "Core/HW/VirtualCamera.h"
#include "Core/Config.h"
#include "Core/HLE/sceCtrl.h"
#include "Core/HLE/sceUsbCam.h"
#include "Core/MemMap.h"
#include "Core/System.h"
#include "ext/jpge/jpge.h"

namespace VirtualCamera {

const char *const DEVICE_NAME = "Virtual camera (AR trap card)";
const char *const DEVICE_NAME_OLD_ROOM = "Virtual camera (old room)";

namespace {

constexpr float PI = 3.14159265f;
constexpr float DEG = PI / 180.0f;

// The room, in metres. Y is up, the table top is y = 0 and the card lies at the origin, with the
// player sitting towards +z. By default the PSP is held where a player would hold it: about 24 cm
// above the table and 19 cm back from the card, looking down at it.
constexpr float BASE_HEIGHT = 0.24f, BASE_BACK = 0.19f;
constexpr float CARD_HALF = 0.062f;   // half the card's width (star tip to tip ~12 cm)
constexpr float ROOM_HALF = 1.6f;     // walls at +-1.6 m
constexpr float ROOM_TOP = 2.2f;
constexpr float TABLE_HALF_X = 0.45f, TABLE_HALF_Z = 0.32f;  // the table top, centred on the card
constexpr float TABLE_THICK = 0.035f;
constexpr float FLOOR_Y = -0.74f;
constexpr float H_FOV = 58.0f * DEG;  // about the PSP camera's

constexpr float MAX_LOOK_UP = 80.0f * DEG;       // from the card to a bit above the horizon
constexpr float ORBIT_SPEED = 150.0f * DEG;      // around the card, per second, full stick:
                                                 // quick enough to dodge shots
constexpr float ORBIT_PITCH_SPEED = 80.0f * DEG; // up and down around it
constexpr float LOOK_PER_SCREEN = 90.0f * DEG;   // how far a drag across the screen turns the view
// The karaoke capture's notes (TKaraoke, table at 0x2477e0), lowest to highest: SI (B), DO (C),
// DOW (C#), MI (E), FA (F), SOL (G). Keys 1..6 play them in that order. Its pitch finder reports
// half the frequency it hears (bin / N * 0.5 * 11050 Hz, at 11025 Hz), so the tones are played an
// octave above the table's values: measured in the game, they come out on its notes.
constexpr int NUM_NOTES = 6;
constexpr double PITCH_SCALE = 11025.0 / (0.5 * 11050.0);
constexpr double NOTE_HZ[NUM_NOTES] = { 493.885 * PITCH_SCALE, 523.25 * PITCH_SCALE, 554.365 * PITCH_SCALE,
	659.255 * PITCH_SCALE, 698.455 * PITCH_SCALE, 783.99 * PITCH_SCALE };
constexpr float HOLD_TO_TICKLE = 0.2f;
constexpr float AIM_IN = 0.15f, AIM_HOLD = 1.2f, AIM_OUT = 0.3f;   // a right click's aim, seconds
constexpr int64_t TAP_US = 70000;   // the tap key's knock           // a left press held this long tickles, not slaps
constexpr float TWIST_MAX = 50.0f * DEG;
constexpr float TWIST_SPEED = 120.0f * DEG;
constexpr float DIST_MIN = 0.45f, DIST_MAX = 3.0f, DIST_SPEED = 1.2f;  // multiples of the default
constexpr float HAND_SPEED = 0.15f;              // metres per second, full stick
constexpr float HAND_REACH = 0.19f;              // how far from the card centre the hand can go
// Invizimals' hand-barrier capture (TCaptureHandBarrier, Roarhide's): the creature charges out to a
// ring 20 game units (15.3 cm) from the card's centre, and the game samples a line of 10 points,
// about 14 cm long, tangent to the ring where it hits. 60% of them must differ in colour from what
// they showed before, and 4 points on a line 9.6 cm out must not (else the charge resets). So past
// 12 cm the hand lies flat along the ring instead of pointing: palm and fingers along the tangent,
// the arm straight out away from the card, resting on the table.
constexpr float BARRIER_START = 0.12f;           // fingertip this far out: the barrier hand
constexpr float BARRIER_MIN_R = 0.155f;          // its middle sits at least this far out
constexpr float BARRIER_DIST = 1.4f;             // while it's out the PSP leans back to this distance
// A slap: the hand comes down from above the table, close to the camera, and lifts away again.
constexpr float HAND_HIGH = 0.10f;               // where a slap starts, above the table
constexpr float HAND_LOW = 0.012f;               // resting on the creature
// Invizimals' crush capture (TCaptureCrush) only captures on frames where the card can't be
// seen, if the card has been hidden for under 0.3 s and the microphone is loud. A loud frame
// with the card in view scares the creature off instead. So the slap is quick, and its bang is
// only heard while the palm is down on the card.
constexpr float SLAP_TIME = 0.06f, SLAP_HOLD = 0.10f, LIFT_TIME = 0.06f;
constexpr float MOUSE_REACH = 0.25f;

// The colours Invizimals tunes to, from its own reference swatches (as the PSP camera saw them):
// desert, ice, jungle, ocean, volcano, rock, light blue, orange, purple, pink.
const uint8_t PANEL_COLORS[10][3] = {
	{196, 189, 61}, {181, 182, 174}, {70, 158, 18}, {57, 80, 131}, {167, 54, 75},
	{138, 73, 36}, {95, 170, 180}, {174, 138, 102}, {154, 98, 141}, {182, 108, 137},
};

struct View {
	bool valid = false;
	uint64_t lastUs = 0;
	float lookYaw = 0.0f, lookPitch = 0.0f;  // looking away from the card, 0/0 = at it
	float tiltYaw = 0.0f, tiltPitch = 0.0f;  // PSP leaned around the card
	float twist = 0.0f;                      // roll
	float dist = 1.0f;                       // distance, times the default
	bool hand = false;
	float handX = 0.0f, handZ = 0.0f;        // fingertip on the table, relative to the card
	float handTime = 0.0f;
	// The mouse hand.
	bool mouseHand = false;
	float slapTime = 0.0f, liftTime = 0.0f;
	bool lifting = false;
	bool slap = false;  // lifts by itself, rather than when the button is released
	uint32_t clicks = 0;
	float shakeTime = 0.0f;  // while the shake key is held
	bool pressing = false;   // the left button is down, not yet a slap or a tickle
	float pressTime = 0.0f;
	float ptrX = 0.5f, ptrY = 0.5f;
};

// Never destroyed: the drawing thread may still be using them while the program exits.
std::mutex &g_viewMutex = *new std::mutex();
View &g_view = *new View();
std::atomic<bool> g_keys[(int)Key::COUNT];
std::atomic<bool> g_pointerDown{ false };
std::atomic<uint32_t> g_pointerClicks{ 0 };  // counts presses, so a click between two frames still slaps
std::atomic<float> g_pointerX{ 0.5f }, g_pointerY{ 0.5f };
// The right button's drag, in millionths of the screen, waiting for the next frame.
std::atomic<int> g_lookDX{ 0 }, g_lookDY{ 0 };
std::atomic<bool> g_looking{ false };
// A quick right click (no drag) turns the camera to the spot under the pointer for a moment, as a
// player aims the PSP at something: Invizimals picks up a spark when the camera points at it
// (TCapturePickSparks: the spark within a cone around the view direction).
std::atomic<bool> g_aimRequest{ false };
std::atomic<int> g_raiseDir{ 0 };   // +1 Page Up held, -1 Page Down held
constexpr float RAISE_SPEED = 0.06f;  // metres a second
// When the pointer last moved over the game screen (steady clock, microseconds).
std::atomic<int64_t> g_pointerMovedUs{ 0 };
std::atomic<bool> g_pointerInside{ false };
// The Invizimals mod's mailbox for the pointer (its EBOOT patch puts it at 0x81700 in the module,
// loaded at 0x08804000, with a magic word): sparks under a moving pointer are picked up.
constexpr uint32_t POINTER_MAILBOX = 0x08804000 + 0x81700;
constexpr uint32_t POINTER_MAILBOX_MAGIC = 0x4b525053;  // 'SPRK'
constexpr int64_t POINTER_ACTIVE_US = 1500000;
// Its click mailbox: the mod counts up a heartbeat while it takes clicks as presses of the cross
// button (Fire Assault's markers); left clicks then go to it as clicks instead of slapping.
constexpr uint32_t CLICKS_SENT = POINTER_MAILBOX + 0x20, GAME_HEARTBEAT = POINTER_MAILBOX + 0x28;
// The living room's hidden symbol the camera is aimed at, for the mod's secret Invizimals (logo id + 1, or 0).
constexpr uint32_t SYMBOL_SEEN = POINTER_MAILBOX + 0x2c;
std::atomic<int64_t> g_gameWantsClicksUs{ -10000000 };
std::atomic<uint32_t> g_gameClicks{ 0 };
std::atomic<float> g_aimX{ 0.5f }, g_aimY{ 0.5f };
float g_lookDownX = 0.0f, g_lookDownY = 0.0f, g_lookTravel = 0.0f;
int64_t g_lookDownUs = 0;
float g_lookLastX = 0.0f, g_lookLastY = 0.0f;  // only touched by the input thread
std::atomic<int> g_zoomSteps{ 0 };
// The note held on the number keys (1..6, lowest to highest), or 0: a flute-like tone in the
// microphone, for Invizimals' karaoke captures.
std::atomic<int> g_note{ 0 };
std::atomic<int> g_micRate{ 11025 };
// The middle mouse button whistles the note at the pointer's height (see NoteAtPointer).
std::atomic<bool> g_whistle{ false };
// Until when (steady clock, microseconds) the slap's bang is in the microphone.
std::atomic<int64_t> g_slapSoundUntil{ 0 };

int64_t NowUs() {
	return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline float Approach(float v, float target, float step) {
	return v < target ? std::min(v + step, target) : std::max(v - step, target);
}

inline uint32_t Hash(uint32_t x) {
	x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; x ^= x >> 16;
	return x;
}

// Value noise in [0,1), for surfaces that aren't perfectly flat colour.
inline float Grain(float u, float v, float scale) {
	int iu = (int)std::floor(u * scale), iv = (int)std::floor(v * scale);
	return (Hash((uint32_t)iu * 73856093u ^ (uint32_t)iv * 19349663u) & 0xFFFF) / 65536.0f;
}

// The trap card in its own coordinates: x right, y towards the player, both -1..1 across the card.
// A white eight-point star (a square and a diamond), a thick black square frame with a white
// centre, and a small black diamond on the player's side that tells the game which way is up.
// Returns 0 for "not card", 1 white, 2 black.
int CardSample(float x, float y) {
	const float ax = std::fabs(x), ay = std::fabs(y);
	const bool body = (ax <= 0.62f && ay <= 0.62f) || (ax + ay <= 0.94f);
	if (!body) {
		return 0;
	}
	if (ax <= 0.46f && ay <= 0.46f && !(ax < 0.25f && ay < 0.25f)) {
		return 2;
	}
	if (std::fabs(x) + std::fabs(y - 0.67f) <= 0.084f) {
		return 2;
	}
	return 1;
}

// This frame's camera and hand.
struct Frame {
	float px, py, pz;      // camera position
	bool hand;
	bool openHand;         // the mouse's slapping hand: flat and open, (hx, hz) is the palm's middle
	bool barrier;          // the blocking hand, flat along the ring around the card, (hx, hz) its middle
	bool radial;           // the pointing hand reaches in from outside the card, towards its middle
	bool shadow;           // the hand casts a shadow on the table and card (the stick's hand)
	float handShade;       // brightness of the hand
	float hx, hy, hz;      // fingertip position
	bool living;           // the living room, not the old room
};

// Whether (x, z), on the hand's plane, is on the hand: palm down, fingers pointing away from the
// player with the index fingertip at (hx, hz).
bool OnHand(const Frame &f, float x, float z) {
	// Left of the card the hand is mirrored, so it always reaches in from the outside.
	float u = f.hx < 0.0f ? x - f.hx : f.hx - x;  // across the hand, + towards the card
	float v = z - f.hz;            // along the hand, + back towards the wrist
	// The tickling fingertip reaches in from outside the card, pointing at its middle, so the arm
	// stays off the creature (the hand activity capture is lost if its body is touched).
	const float r = std::sqrt(f.hx * f.hx + f.hz * f.hz);
	if (f.radial && r > 0.01f) {
		const float ex = f.hx / r, ez = f.hz / r;
		v = (x - f.hx) * ex + (z - f.hz) * ez;
		u = (x - f.hx) * -ez + (z - f.hz) * ex;
	}
	// Index finger, then the others shorter and to the right, then the palm and wrist.
	// Pointing with the index and middle fingers; the other two are curled under the palm.
	const float fu[2] = { 0.0f, -0.017f };
	const float fstart[2] = { 0.0f, 0.004f };
	for (int i = 0; i < 2; i++) {
		if (std::fabs(u - fu[i]) < 0.0075f && v > fstart[i] && v < 0.075f) {
			return true;
		}
	}
	const float pu = (u + 0.024f) / 0.034f, pv = (v - 0.095f) / 0.040f;
	if (pu * pu + pv * pv <= 1.0f) {
		return true;
	}
	const float tu = (u - 0.018f) / 0.010f, tv = (v - 0.085f) / 0.030f;
	if (tu * tu + tv * tv <= 1.0f) {
		return true;
	}
	return std::fabs(u + 0.024f) < 0.028f && v > 0.095f && v < 0.20f;  // wrist and arm
}

// The slapping hand: an open palm big enough to cover the whole card, fingers spread away from
// the player, the wrist and arm coming in from the player's side.
bool OnOpenHand(const Frame &f, float x, float z) {
	const float du = x - f.hx, dv = z - f.hz;
	const float pu = du / 0.068f, pv = dv / 0.072f;
	if (pu * pu + pv * pv <= 1.0f) {
		return true;
	}
	const float fingers[4] = { -0.046f, -0.016f, 0.014f, 0.042f };
	const float tips[4] = { -0.125f, -0.145f, -0.140f, -0.115f };
	for (int i = 0; i < 4; i++) {
		if (std::fabs(du - fingers[i]) < 0.012f && dv < -0.03f && dv > tips[i]) {
			return true;
		}
	}
	const float tu = (du - 0.078f) / 0.016f, tv = (dv + 0.01f) / 0.042f;  // thumb
	if (tu * tu + tv * tv <= 1.0f) {
		return true;
	}
	return std::fabs(du) < 0.042f && dv > 0.0f && dv < 0.30f;  // wrist and arm
}

// The blocking hand: lying flat, fingers along the ring (u), the arm going straight out (v > 0).
bool OnBarrierHand(const Frame &f, float x, float z) {
	const float r = std::sqrt(f.hx * f.hx + f.hz * f.hz);
	const float ex = f.hx / r, ez = f.hz / r;         // out from the card
	const float du = (x - f.hx) * -ez + (z - f.hz) * ex, dv = (x - f.hx) * ex + (z - f.hz) * ez;
	if (du > -0.055f && du < 0.03f && std::fabs(dv) < 0.042f) {
		return true;  // palm
	}
	const float fv[4] = { -0.030f, -0.010f, 0.010f, 0.030f };
	const float tips[4] = { 0.085f, 0.100f, 0.098f, 0.080f };
	for (int i = 0; i < 4; i++) {
		if (std::fabs(dv - fv[i]) < 0.0085f && du >= 0.03f && du < tips[i]) {
			return true;
		}
	}
	const float tu = (du + 0.06f) / 0.03f, tv = (dv + 0.03f) / 0.011f;   // thumb
	if (tu * tu + tv * tv <= 1.0f) {
		return true;
	}
	return std::fabs(du + 0.02f) < 0.032f && dv > 0.0f && dv < 0.26f;  // wrist and arm
}

// The living room: the default room. A lounge around the coffee table with the card on it, where each
// of Invizimals' tuning colours is on something you'd find in one: the mustard armchair (desert),
// the curtains (ice), the house plant (jungle), the sofa behind the player (ocean), the red armchair
// (volcano), the brick chimney breast (rock), the sky through the window (light blue), the leather
// pouffe (orange), the throw on the sofa (purple) and its cushions (pink). Everything else keeps away
// from those colours (as the PSP camera saw them, PANEL_COLORS), so only those objects tune.
// Six symbols are hidden around it too, Invizimals' secret logos (logos.xml), for the mod's EBOOT.
// The old room (coloured panels on the walls) is still there, as its own camera device.
namespace room {

constexpr float FLOOR_Y = -0.45f, CEIL_Y = 2.05f, RX = 2.1f, RZ = 1.9f;
// The window, in the left wall (x = -RX).
constexpr float WZ0 = -0.9f, WZ1 = 0.5f, WY0 = 0.25f, WY1 = 1.75f;
constexpr float FIRE_Z = -0.45f, BREAST_X = RX - 0.4f;   // the chimney breast's front, on the right wall
constexpr float SOFA_Z = 0.95f;

enum Mat : uint8_t {
	WHITE, BLACK, DARK, WOOD_DARK, BOOK_A, BOOK_B, BOOK_C, TABLE, BRICK, FIREBOX, SHADE_GLOW,
	// The tuning colours, in PANEL_COLORS order.
	H_DESERT, H_ICE, H_JUNGLE, H_OCEAN, H_VOLCANO, H_ROCK, H_LBLUE, H_ORANGE, H_PURPLE, H_PINK,
};

struct Box { float x0, y0, z0, x1, y1, z1; Mat mat; };
struct Cyl { float cx, cz, r, y0, y1; Mat mat; };
struct Ell { float cx, cy, cz, rx, ry, rz; Mat mat; };
// Objects near each other, with their bounds, so most rays test only a few.
struct Group {
	std::vector<Box> boxes;
	std::vector<Cyl> cyls;
	std::vector<Ell> ells;
	float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
	void Grow(float ax, float ay, float az, float bx, float by, float bz) {
		x0 = std::min(x0, ax); y0 = std::min(y0, ay); z0 = std::min(z0, az);
		x1 = std::max(x1, bx); y1 = std::max(y1, by); z1 = std::max(z1, bz);
	}
	void B(float ax, float ay, float az, float bx, float by, float bz, Mat m) {
		boxes.push_back({ ax, ay, az, bx, by, bz, m });
		Grow(ax, ay, az, bx, by, bz);
	}
	void C(float cx, float cz, float r, float ya, float yb, Mat m) {
		cyls.push_back({ cx, cz, r, ya, yb, m });
		Grow(cx - r, ya, cz - r, cx + r, yb, cz + r);
	}
	void E(float cx, float cy, float cz, float rx, float ry, float rz, Mat m) {
		ells.push_back({ cx, cy, cz, rx, ry, rz, m });
		Grow(cx - rx, cy - ry, cz - rz, cx + rx, cy + ry, cz + rz);
	}
};

// A hidden symbol: flat on a surface facing along +-x or +-z, centred at (cx, cy, cz).
struct Symbol {
	const char *file;     // its picture, PSP/SYSTEM/vcam_symbols/<file>.png (from the player's own game)
	float cx, cy, cz;
	int axis;             // 0: the surface faces along x, 2: along z
	float sign;           // which way it faces
	float half;           // half its width, in metres
	bool ink;             // drawn as ink straight on the surface (else on a white card)
};
// In logos.xml's order, so the mailbox gets the game's logo id + 1.
const Symbol SYMBOLS[6] = {
	{ "rare_carnosaur",    BREAST_X - 0.001f, FLOOR_Y + 0.30f, FIRE_Z + 0.52f, 0, -1.0f, 0.10f, true },   // soot on the bricks, beside the fire
	{ "rare_scissorbeak",  -RX + 0.091f, WY0 - 0.33f, WZ0 + 0.35f, 0, 1.0f, 0.09f, false },             // a sticker on the radiator
	{ "rare_nessie",       0.62f, FLOOR_Y + 0.25f, -RZ + 0.421f, 2, 1.0f, 0.08f, false },               // a drawing taped to the TV cabinet
	{ "rare_spider",       -RX + 0.031f, 1.0f, 1.6f, 0, 1.0f, 0.12f, false },                           // a framed print past the plant
	{ "rare_jackal",       -0.6f, 1.0f, RZ - 0.031f, 2, -1.0f, 0.12f, false },                          // a framed print over the sofa
	{ "rare_flamigerodon", BREAST_X - 0.021f, 1.05f, FIRE_Z, 0, -1.0f, 0.13f, false },                   // a tile above the mantelpiece
};

struct Scene {
	std::vector<Group> groups;
	// The symbols' pictures, 32x32 grey levels (0 ink .. 255 paper), or empty for a stand-in.
	std::vector<uint8_t> symbolPix[6];
	bool loaded = false;
};

Scene &BuildScene() {
	static Scene &s = *new Scene();
	if (s.loaded) {
		return s;
	}
	s.loaded = true;
	const float F = FLOOR_Y;
	// The coffee table (its top is drawn on its own, with the card), its lower shelf, legs, a mug and a book.
	{
		Group g;
		g.B(-0.40f, F + 0.11f, -0.27f, 0.40f, F + 0.13f, 0.27f, TABLE);
		for (float sx : { -1.0f, 1.0f }) for (float sz : { -1.0f, 1.0f })
			g.B(sx * 0.40f - 0.0225f, F, sz * 0.27f - 0.0225f, sx * 0.40f + 0.0225f, -0.035f, sz * 0.27f + 0.0225f, TABLE);
		g.C(0.33f, -0.18f, 0.04f, 0.0f, 0.09f, WHITE);
		g.B(-0.385f, 0.0f, 0.065f, -0.235f, 0.025f, 0.275f, BOOK_A);
		s.groups.push_back(g);
	}
	// The sofa behind the player (ocean), with pink cushions and a purple throw over its right end.
	{
		Group g;
		const float Z = SOFA_Z;
		g.B(-1.0f, F + 0.12f, Z, 1.0f, F + 0.32f, Z + 0.9f, H_OCEAN);
		g.B(-0.95f, F + 0.32f, Z + 0.02f, 0.95f, F + 0.46f, Z + 0.66f, H_OCEAN);
		g.B(-1.0f, F + 0.32f, Z + 0.68f, 1.0f, F + 0.85f, Z + 0.9f, H_OCEAN);
		g.B(-1.11f, F + 0.27f, Z, -0.93f, F + 0.57f, Z + 0.9f, H_OCEAN);
		g.B(0.93f, F + 0.27f, Z, 1.11f, F + 0.57f, Z + 0.9f, H_OCEAN);
		for (float sx : { -0.85f, 0.85f }) for (float sz : { 0.06f, 0.84f })
			g.B(sx - 0.02f, F, Z + sz - 0.02f, sx + 0.02f, F + 0.12f, Z + sz + 0.02f, DARK);
		g.B(-0.83f, F + 0.46f, Z + 0.54f, -0.43f, F + 0.84f, Z + 0.68f, H_PINK);
		g.B(-0.42f, F + 0.46f, Z + 0.56f, -0.04f, F + 0.82f, Z + 0.68f, H_PINK);
		g.B(0.32f, F + 0.46f, Z + 0.54f, 0.74f, F + 0.84f, Z + 0.68f, H_PINK);
		g.B(0.30f, F + 0.46f, Z - 0.005f, 0.96f, F + 0.485f, Z + 0.6f, H_PURPLE);
		g.B(0.30f, F + 0.20f, Z - 0.025f, 0.96f, F + 0.485f, Z - 0.005f, H_PURPLE);
		// A framed print on the wall above it. Its frame is white: a dark frame round a light print looks
		// like a trap card to the game.
		g.B(-0.87f, 0.73f, RZ - 0.03f, -0.33f, 1.27f, RZ, WHITE);
		s.groups.push_back(g);
	}
	// The TV wall, in front of the player: a white cabinet, the TV (off) and shelves either side.
	{
		Group g;
		const float Z = -RZ;
		g.B(-0.9f, F + 0.04f, Z, 0.9f, F + 0.46f, Z + 0.42f, WHITE);
		for (float sx : { -0.82f, 0.82f }) g.B(sx - 0.02f, F, Z + 0.03f, sx + 0.02f, F + 0.04f, Z + 0.41f, BLACK);
		g.B(-0.62f, 0.32f, Z + 0.07f, 0.62f, 1.04f, Z + 0.11f, BLACK);
		g.B(-0.15f, F + 0.46f, Z + 0.1f, 0.15f, F + 0.5f, Z + 0.3f, BLACK);
		g.B(-0.02f, F + 0.5f, Z + 0.08f, 0.02f, 0.33f, Z + 0.12f, BLACK);
		const Mat books[3] = { BOOK_A, BOOK_B, BOOK_C };
		for (float sx : { -1.0f, 1.0f }) {
			const float x0 = sx * 1.25f;
			int k = 0;
			for (float sh : { 0.55f, 0.95f, 1.35f }) {
				g.B(x0 - 0.31f, sh - 0.015f, Z, x0 + 0.31f, sh + 0.015f, Z + 0.22f, WHITE);
				float x = x0 - 0.27f;
				const int n = 5 + (k + (sx > 0 ? 2 : 0)) % 3;
				for (int i = 0; i < n; i++) {
					const float bw = 0.025f + ((i * 7 + k * 3) % 5) * 0.006f, bh = 0.17f + ((i * 5 + k) % 4) * 0.025f;
					g.B(x, sh + 0.015f, Z + 0.04f, x + bw, sh + 0.015f + bh, Z + 0.19f, books[(i + k + (sx > 0 ? 1 : 0)) % 3]);
					x += bw + 0.003f;
				}
				g.E(x0 + 0.18f, sh + 0.09f, Z + 0.11f, 0.06f, 0.078f, 0.06f, DARK);
				k++;
			}
		}
		s.groups.push_back(g);
	}
	// The fireplace on the right wall (rock), with the red armchair beside it (volcano) and a lamp.
	{
		Group g;
		g.B(RX - 0.41f, F, FIRE_Z - 0.31f, RX - 0.1f, F + 0.55f, FIRE_Z + 0.31f, FIREBOX);
		g.B(BREAST_X, F, FIRE_Z - 0.7f, RX, CEIL_Y, FIRE_Z + 0.7f, BRICK);
		g.B(RX - 0.62f, F + 0.89f, FIRE_Z - 0.8f, RX, F + 0.95f, FIRE_Z + 0.8f, WHITE);
		g.B(RX - 0.7f, F, FIRE_Z - 0.75f, RX, F + 0.04f, FIRE_Z + 0.75f, DARK);
		g.C(RX - 0.3f, FIRE_Z - 0.5f, 0.045f, F + 0.95f, F + 1.17f, DARK);
		g.C(RX - 0.3f, FIRE_Z + 0.45f, 0.03f, F + 0.95f, F + 1.09f, WHITE);
		g.B(BREAST_X - 0.02f, 0.88f, FIRE_Z - 0.17f, BREAST_X, 1.22f, FIRE_Z + 0.17f, WHITE);   // the tile
		// The armchair, facing the table.
		g.B(0.8f, F + 0.14f, 0.15f, 1.6f, F + 0.36f, 0.95f, H_VOLCANO);
		g.B(1.42f, F + 0.35f, 0.15f, 1.6f, F + 0.85f, 0.95f, H_VOLCANO);
		g.B(0.8f, F + 0.35f, 0.15f, 1.6f, F + 0.61f, 0.29f, H_VOLCANO);
		g.B(0.8f, F + 0.35f, 0.81f, 1.6f, F + 0.61f, 0.95f, H_VOLCANO);
		g.B(0.86f, F + 0.36f, 0.29f, 1.42f, F + 0.48f, 0.81f, H_VOLCANO);
		for (float sx : { 0.84f, 1.56f }) for (float sz : { 0.19f, 0.91f })
			g.B(sx - 0.02f, F, sz - 0.02f, sx + 0.02f, F + 0.14f, sz + 0.02f, DARK);
		// The floor lamp.
		g.C(1.6f, 1.45f, 0.16f, F, F + 0.03f, BLACK);
		g.C(1.6f, 1.45f, 0.012f, F, F + 1.38f, BLACK);
		g.C(1.6f, 1.45f, 0.2f, F + 1.36f, F + 1.64f, SHADE_GLOW);
		s.groups.push_back(g);
	}
	// The window wall: curtains (ice), the radiator, the window frame, the house plant (jungle), a
	// framed print behind it, the mustard armchair in the corner (desert) and the leather pouffe (orange).
	{
		Group g;
		g.B(-RX + 0.02f, F + 0.03f, WZ0 - 0.37f, -RX + 0.16f, CEIL_Y - 0.1f, WZ0 + 0.05f, H_ICE);
		g.B(-RX + 0.02f, F + 0.03f, WZ1 - 0.05f, -RX + 0.16f, CEIL_Y - 0.1f, WZ1 + 0.37f, H_ICE);
		g.B(-RX + 0.03f, WY0 - 0.58f, WZ0 + 0.1f, -RX + 0.09f, WY0 - 0.08f, WZ1 - 0.1f, WHITE);
		g.B(-RX, WY0 - 0.04f, WZ0 - 0.06f, -RX + 0.14f, WY0, WZ1 + 0.06f, WHITE);
		g.B(-RX, WY1, WZ0 - 0.04f, -RX + 0.05f, WY1 + 0.05f, WZ1 + 0.04f, WHITE);
		g.B(-RX, WY0, WZ0 - 0.04f, -RX + 0.05f, WY1, WZ0, WHITE);
		g.B(-RX, WY0, WZ1, -RX + 0.05f, WY1, WZ1 + 0.04f, WHITE);
		g.B(-RX, WY0, (WZ0 + WZ1) / 2 - 0.015f, -RX + 0.03f, WY1, (WZ0 + WZ1) / 2 + 0.015f, WHITE);
		g.B(-RX, 0.73f, 1.33f, -RX + 0.03f, 1.27f, 1.87f, WHITE);   // the print's frame (white, like the other one)
		// The plant: a white pot and long leaves fanning out of it.
		g.C(-1.65f, 0.75f, 0.17f, F, F + 0.36f, WHITE);
		uint32_t seed = 7;
		auto rnd = [&]() { seed = seed * 1103515245u + 12345u; return ((seed >> 8) & 0xFFFF) / 65536.0f; };
		for (int i = 0; i < 18; i++) {
			const float a = i * 2.4f, h = 0.45f + rnd() * 0.9f, r = 0.1f + rnd() * 0.28f;
			g.E(-1.65f + std::cos(a) * r, F + 0.36f + h, 0.75f + std::sin(a) * r, 0.09f + 0.05f * rnd(), 0.03f, 0.09f + 0.05f * rnd(), H_JUNGLE);
		}
		// The armchair in the corner, facing the room.
		g.B(-1.75f, F + 0.14f, -1.65f, -0.95f, F + 0.36f, -0.85f, H_DESERT);
		g.B(-1.75f, F + 0.35f, -1.65f, -0.95f, F + 0.85f, -1.47f, H_DESERT);
		g.B(-1.75f, F + 0.35f, -1.65f, -1.61f, F + 0.61f, -0.85f, H_DESERT);
		g.B(-1.09f, F + 0.35f, -1.65f, -0.95f, F + 0.61f, -0.85f, H_DESERT);
		g.B(-1.61f, F + 0.36f, -1.47f, -1.09f, F + 0.48f, -0.9f, H_DESERT);
		for (float sx : { -1.71f, -0.99f }) for (float sz : { -1.61f, -0.89f })
			g.B(sx - 0.02f, F, sz - 0.02f, sx + 0.02f, F + 0.14f, sz + 0.02f, DARK);
		g.C(-0.95f, 0.3f, 0.26f, F, F + 0.4f, H_ORANGE);
		s.groups.push_back(g);
	}
	// The symbols' pictures, if the player has put them in place (vcam_symbols, from their own game).
	for (int i = 0; i < 6; i++) {
		const Path path = GetSysDirectory(DIRECTORY_SYSTEM) / "vcam_symbols" / (std::string(SYMBOLS[i].file) + ".png");
		size_t size = 0;
		uint8_t *data = File::ReadLocalFile(path, &size);
		if (!data) {
			continue;
		}
		int w = 0, h = 0;
		unsigned char *img = nullptr;
		if (pngLoadPtr(data, size, &w, &h, &img) == 1 && w > 0 && h > 0) {
			std::vector<uint8_t> &pix = s.symbolPix[i];
			pix.resize(32 * 32);
			for (int y = 0; y < 32; y++) {
				for (int x = 0; x < 32; x++) {
					const unsigned char *p = img + ((y * h / 32) * w + (x * w / 32)) * 4;
					// Transparent counts as paper.
					const float lum = (p[0] * 0.3f + p[1] * 0.59f + p[2] * 0.11f) * p[3] / 255.0f + 255.0f * (1.0f - p[3] / 255.0f);
					pix[y * 32 + x] = (uint8_t)std::clamp(lum, 0.0f, 255.0f);
				}
			}
		}
		free(img);
		delete[] data;
	}
	return s;
}

// The colour of each material, as the PSP camera would see it.
const uint8_t MAT_RGB[][3] = {
	{ 244, 242, 238 }, { 22, 22, 24 }, { 34, 33, 36 }, { 52, 38, 30 }, { 38, 42, 52 }, { 54, 40, 38 }, { 34, 46, 40 },
	{ 0, 0, 0 }, { 0, 0, 0 }, { 14, 12, 12 }, { 246, 236, 214 },
	{ 196, 189, 61 }, { 181, 182, 174 }, { 70, 158, 18 }, { 57, 80, 131 }, { 167, 54, 75 },
	{ 138, 73, 36 }, { 95, 170, 180 }, { 174, 138, 102 }, { 154, 98, 141 }, { 182, 108, 137 },
};

inline bool HitBox(const Box &b, float ox, float oy, float oz, float idx, float idy, float idz, float tMax, float *tOut, int *axis) {
	float t0 = 0.0f, t1 = tMax;
	int ax = -1;
	const float lo[3] = { b.x0, b.y0, b.z0 }, hi[3] = { b.x1, b.y1, b.z1 }, o[3] = { ox, oy, oz }, id[3] = { idx, idy, idz };
	for (int k = 0; k < 3; k++) {
		float ta = (lo[k] - o[k]) * id[k], tb = (hi[k] - o[k]) * id[k];
		if (ta > tb) std::swap(ta, tb);
		if (ta > t0) { t0 = ta; ax = k; }
		if (tb < t1) t1 = tb;
		if (t0 > t1) return false;
	}
	if (ax < 0) return false;   // inside the box
	*tOut = t0;
	*axis = ax;
	return true;
}

inline bool HitBounds(const Group &g, float ox, float oy, float oz, float idx, float idy, float idz, float tMax) {
	float t0 = 0.0f, t1 = tMax;
	const float lo[3] = { g.x0, g.y0, g.z0 }, hi[3] = { g.x1, g.y1, g.z1 }, o[3] = { ox, oy, oz }, id[3] = { idx, idy, idz };
	for (int k = 0; k < 3; k++) {
		float ta = (lo[k] - o[k]) * id[k], tb = (hi[k] - o[k]) * id[k];
		if (ta > tb) std::swap(ta, tb);
		t0 = std::max(t0, ta);
		t1 = std::min(t1, tb);
		if (t0 > t1) return false;
	}
	return true;
}

struct Hit {
	float t = 1e9f;
	float nx = 0, ny = 0, nz = 0;
	int mat = -1;
	int kind = 0;   // 0 nothing, 1 object, 2 floor, 3 wall (x), 4 wall (z), 5 ceiling, 6 sky, 7 table top, 8 table edge
};

// The nearest surface along the ray from (ox, oy, oz) towards (dx, dy, dz).
void Trace(const Scene &s, float ox, float oy, float oz, float dx, float dy, float dz, Hit *h) {
	const float idx = 1.0f / (dx != 0.0f ? dx : 1e-9f), idy = 1.0f / (dy != 0.0f ? dy : 1e-9f), idz = 1.0f / (dz != 0.0f ? dz : 1e-9f);
	// The room's shell.
	if (dy < 0.0f) {
		const float t = (FLOOR_Y - oy) / dy;
		if (t < h->t) { h->t = t; h->kind = 2; h->nx = 0; h->ny = 1; h->nz = 0; }
		// The table top and its edges (the top itself carries the card).
		const float tt = -oy / dy;
		if (tt > 0.0f && tt < h->t && std::fabs(ox + dx * tt) <= 0.45f && std::fabs(oz + dz * tt) <= 0.32f) {
			h->t = tt; h->kind = 7; h->nx = 0; h->ny = 1; h->nz = 0;
		}
	} else if (dy > 0.0f) {
		const float t = (CEIL_Y - oy) / dy;
		if (t < h->t) { h->t = t; h->kind = 5; h->nx = 0; h->ny = -1; h->nz = 0; }
	}
	if (dx != 0.0f) {
		const float t = ((dx > 0 ? RX : -RX) - ox) * idx;
		if (t > 0.0f && t < h->t) {
			const float y = oy + dy * t, z = oz + dz * t;
			if (dx < 0 && y > WY0 && y < WY1 && z > WZ0 && z < WZ1) {
				// Through the window, to the sky and the garden.
				const float ts = (-RX - 0.8f - ox) * idx;
				h->t = ts; h->kind = 6;
			} else {
				h->t = t; h->kind = 3; h->nx = dx > 0 ? -1.0f : 1.0f; h->ny = 0; h->nz = 0;
			}
		}
	}
	if (dz != 0.0f) {
		const float t = ((dz > 0 ? RZ : -RZ) - oz) * idz;
		if (t > 0.0f && t < h->t) { h->t = t; h->kind = 4; h->nx = 0; h->ny = 0; h->nz = dz > 0 ? -1.0f : 1.0f; }
	}
	{
		// The table top's edge.
		Box top{ -0.45f, -0.035f, -0.32f, 0.45f, 0.0f, 0.32f, TABLE };
		float t;
		int ax;
		if (HitBox(top, ox, oy, oz, idx, idy, idz, h->t, &t, &ax) && ax != 1) {
			h->t = t; h->kind = 8; h->mat = TABLE;
			h->nx = ax == 0 ? (dx > 0 ? -1.0f : 1.0f) : 0.0f; h->ny = 0; h->nz = ax == 2 ? (dz > 0 ? -1.0f : 1.0f) : 0.0f;
		}
	}
	for (const Group &g : s.groups) {
		if (!HitBounds(g, ox, oy, oz, idx, idy, idz, h->t)) {
			continue;
		}
		for (const Box &b : g.boxes) {
			float t;
			int ax;
			if (HitBox(b, ox, oy, oz, idx, idy, idz, h->t, &t, &ax)) {
				h->t = t; h->kind = 1; h->mat = b.mat;
				h->nx = ax == 0 ? (dx > 0 ? -1.0f : 1.0f) : 0.0f;
				h->ny = ax == 1 ? (dy > 0 ? -1.0f : 1.0f) : 0.0f;
				h->nz = ax == 2 ? (dz > 0 ? -1.0f : 1.0f) : 0.0f;
			}
		}
		for (const Cyl &c : g.cyls) {
			// The side, then the top.
			const float px = ox - c.cx, pz = oz - c.cz;
			const float a = dx * dx + dz * dz, bq = px * dx + pz * dz, cq = px * px + pz * pz - c.r * c.r;
			const float disc = bq * bq - a * cq;
			if (a > 0.0f && disc >= 0.0f) {
				const float t = (-bq - std::sqrt(disc)) / a;
				const float y = oy + dy * t;
				if (t > 0.0f && t < h->t && y >= c.y0 && y <= c.y1) {
					h->t = t; h->kind = 1; h->mat = c.mat;
					h->nx = (px + dx * t) / c.r; h->ny = 0; h->nz = (pz + dz * t) / c.r;
				}
			}
			if (dy < 0.0f) {
				const float t = (c.y1 - oy) / dy;
				const float x = px + dx * t, z = pz + dz * t;
				if (t > 0.0f && t < h->t && x * x + z * z <= c.r * c.r) {
					h->t = t; h->kind = 1; h->mat = c.mat; h->nx = 0; h->ny = 1; h->nz = 0;
				}
			}
		}
		for (const Ell &e : g.ells) {
			// In the ellipsoid's own space it's a unit sphere.
			const float px = (ox - e.cx) / e.rx, py = (oy - e.cy) / e.ry, pz = (oz - e.cz) / e.rz;
			const float qx = dx / e.rx, qy = dy / e.ry, qz = dz / e.rz;
			const float a = qx * qx + qy * qy + qz * qz, bq = px * qx + py * qy + pz * qz, cq = px * px + py * py + pz * pz - 1.0f;
			const float disc = bq * bq - a * cq;
			if (disc < 0.0f) continue;
			const float t = (-bq - std::sqrt(disc)) / a;
			if (t > 0.0f && t < h->t) {
				h->t = t; h->kind = 1; h->mat = e.mat;
				float nx = (px + qx * t) / e.rx, ny = (py + qy * t) / e.ry, nz = (pz + qz * t) / e.rz;
				const float l = std::sqrt(nx * nx + ny * ny + nz * nz);
				h->nx = nx / l; h->ny = ny / l; h->nz = nz / l;
			}
		}
	}
}

// The trap card, drawn like the printed one: a white card with a red rim, light grey line work,
// and in the middle what the game tracks (the black frame with its white centre and the small black
// diamond on the player's side), exactly as CardSample has them. x right, y towards the player,
// in CARD_HALF units. Returns false off the card.
bool CardStyled(float x, float y, float *r, float *g, float *b) {
	const int c = CardSample(x, y);
	if (c == 2) {
		*r = 22; *g = 22; *b = 24;
		return true;
	}
	const float ax = std::fabs(x), ay = std::fabs(y);
	constexpr float W = 0.98f, H = 1.33f, CR = 0.14f;
	if (ax > W || ay > H) {
		return false;
	}
	if (ax > W - CR && ay > H - CR) {
		const float cx = ax - (W - CR), cy = ay - (H - CR);
		if (cx * cx + cy * cy > CR * CR) return false;
	}
	*r = 236; *g = 236; *b = 230;
	// The red rim, a little in from the edge.
	const float edge = std::min(W - ax, H - ay);
	if (edge > 0.045f && edge < 0.07f) {
		*r = 196; *g = 52; *b = 48;
		return true;
	}
	if (ax <= 0.47f && ay <= 0.47f) {
		return true;   // the frame's white centre and border stay plain
	}
	if (std::fabs(x) + std::fabs(y - 0.67f) <= 0.12f) {
		return true;   // clear around the diamond
	}
	const float grey[3] = { 196, 196, 192 };
	bool line = false;
	// The tracks round the frame, with a box at each corner.
	const float ring = std::max(ax, ay);
	if (std::fabs(ring - 0.58f) < 0.016f && !(ax > 0.5f && ay > 0.5f)) line = true;
	if (std::fabs(ax - 0.66f) < 0.11f && std::fabs(ay - 0.66f) < 0.11f) {
		const float bx = std::fabs(ax - 0.66f), by = std::fabs(ay - 0.66f);
		if (std::max(bx, by) > 0.088f || (bx < 0.03f && by < 0.03f)) line = true;
	}
	// Diagonal lines across the rest of the card.
	if (edge > 0.09f && ring > 0.8f) {
		const float d = std::fmod(std::fabs(x + y) + 10.0f, 0.22f), e = std::fmod(std::fabs(x - y) + 10.0f, 0.22f);
		if (d < 0.02f || e < 0.02f) line = true;
	}
	if (line) {
		*r = grey[0]; *g = grey[1]; *b = grey[2];
	}
	return true;
}

// Brick, wood and the rest, with a little texture so nothing is perfectly flat.
void Surface(const Hit &h, float x, float y, float z, float *r, float *g, float *b) {
	auto set = [&](const uint8_t *c, float k) { *r = c[0] * k; *g = c[1] * k; *b = c[2] * k; };
	const float L[3] = { -0.77f, 0.62f, -0.12f };   // light from the window
	const float ndl = std::max(0.0f, h.nx * L[0] + h.ny * L[1] + h.nz * L[2]);
	switch (h.kind) {
	case 2: {
		// Dark oak boards, with a charcoal rug under the table.
		if (std::fabs(x) < 1.0f && z > -0.65f && z < 0.75f) {
			const float bx = std::min(1.0f - std::fabs(x), std::min(z + 0.65f, 0.75f - z));
			const bool border = (bx > 0.05f && bx < 0.075f) || (bx > 0.11f && bx < 0.12f);
			const float gr = 0.9f + 0.1f * Grain(x, z, 260.0f);
			const float under = (std::fabs(x) < 0.47f && std::fabs(z) < 0.34f) ? 0.62f : 1.0f;
			const float v = (border ? 62.0f : 44.0f) * gr * under;
			*r = v; *g = v; *b = v * 1.1f;
			return;
		}
		const float plank = (z + 10.0f) / 0.2f;
		const int pi = (int)std::floor(plank);
		const float inP = plank - pi;
		const float tone = 0.85f + 0.15f * ((Hash((uint32_t)pi * 2654435761u) & 0xFF) / 255.0f);
		const float grain = 0.93f + 0.07f * std::sin(z * 120.0f + 2.0f * std::sin(x * 3.0f + pi));
		const float seam = (inP < 0.03f) ? 0.6f : 1.0f;
		const float k = tone * grain * seam;
		*r = 72 * k; *g = 52 * k; *b = 38 * k;
		return;
	}
	case 3:
	case 4: {
		const float gr = 0.985f + 0.015f * Grain(x + z, y, 40.0f);
		*r = 246 * gr; *g = 243 * gr; *b = 237 * gr;
		if (y < FLOOR_Y + 0.08f) { *r = 252; *g = 252; *b = 250; }   // skirting
		return;
	}
	case 5:
		if ((x * x + (z - 0.2f) * (z - 0.2f)) < 0.04f) { *r = *g = *b = 255; return; }   // the ceiling light
		*r = 250; *g = 249; *b = 246;
		return;
	case 6: {
		// A clear sky in the light blue tuning colour, a hedge and a lawn below it.
		const float k = std::clamp((y - 0.4f) / 1.6f, 0.0f, 1.0f);
		const float hedge = 0.42f + 0.05f * std::fabs(std::sin(z * 9.0f));
		if (y < 0.33f) { *r = 92; *g = 107; *b = 79; }
		else if (y < hedge) { *r = 47; *g = 64; *b = 48; }
		else { *r = 104 - 16 * k; *g = 178 - 15 * k; *b = 188 - 12 * k; }
		return;
	}
	case 7:
	case 8: {
		// Walnut: long boards with grain, knots and a satin sheen, darker at the edges.
		const float board = (z + 0.32f) / 0.128f;
		const int bi = (int)std::floor(board);
		const float inB = board - bi;
		const float tone = 0.86f + 0.14f * ((Hash((uint32_t)bi * 2246822519u) & 0xFF) / 255.0f);
		const float ring = std::sin((z * 160.0f + 3.0f * std::sin(x * 4.0f + bi * 1.7f) + 1.4f * std::sin(x * 13.0f + bi)) );
		const float knotX = -0.3f + 0.2f * bi, kd = (x - knotX) * (x - knotX) * 400.0f + (inB - 0.5f) * (inB - 0.5f) * 30.0f;
		const float knot = kd < 1.0f ? 0.8f + 0.2f * kd : 1.0f;
		const float grain = (0.9f + 0.1f * ring) * (0.95f + 0.05f * Grain(x * 0.15f, z, 220.0f)) * knot;
		const float seam = (inB < 0.015f || inB > 0.985f) ? 0.7f : 1.0f;
		const float rim = h.kind == 8 ? 0.7f : (std::min(0.45f - std::fabs(x), 0.32f - std::fabs(z)) < 0.012f ? 0.72f : 1.0f);
		const float sheen = h.kind == 7 ? 1.0f + 0.08f * std::max(0.0f, 1.0f - std::fabs(x + 0.1f) * 3.0f) : 1.0f;
		const float k = tone * grain * seam * rim * sheen;
		*r = 112 * k; *g = 74 * k; *b = 48 * k;
		return;
	}
	default:
		break;
	}
	const int m = h.mat;
	if (m == BRICK) {
		// Brick in the rock tuning colour, with mortar close to it so the whole breast tunes.
		const float u = (h.nx != 0.0f) ? z : x;
		const float row = (y + 10.0f) / 0.075f;
		const int ri = (int)std::floor(row);
		const float col = (u + 10.0f + (ri & 1) * 0.11f) / 0.22f;
		const bool mortar = (row - ri) < 0.12f || (col - std::floor(col)) < 0.05f;
		const float j = ((Hash((uint32_t)ri * 73856093u ^ (uint32_t)std::floor(col) * 19349663u) & 0xFF) / 255.0f - 0.5f) * 14.0f;
		const float k = 0.9f + 0.12f * ndl;
		if (mortar) { *r = (158) * k; *g = (87) * k; *b = (48) * k; }
		else { *r = (138 + j) * k; *g = (73 + j * 0.6f) * k; *b = (36 + j * 0.4f) * k; }
		return;
	}
	if (m == FIREBOX) {
		// Inside the fireplace: dark, with a small fire glowing at the bottom.
		const float fy = y - FLOOR_Y, fz = z - FIRE_Z;
		const float t = (float)((NowUs() / 1000) % 100000) / 1000.0f;
		const float flame = 0.18f + 0.05f * std::sin(fz * 40.0f + t * 9.0f) + 0.03f * std::sin(fz * 90.0f - t * 23.0f);
		if (h.nx < 0.0f && fy < flame && std::fabs(fz) < 0.22f) {
			const float k = 1.0f - fy / flame;
			*r = 255; *g = 120 + 100 * k; *b = 40 + 60 * k;
			return;
		}
		*r = 14 + 30 * std::max(0.0f, 0.3f - fy); *g = 12; *b = 12;
		return;
	}
	if (m == TABLE) {
		Hit hh = h; hh.kind = 8;
		Surface(hh, x, y, z, r, g, b);
		return;
	}
	const uint8_t *c = MAT_RGB[m];
	if (m >= H_DESERT) {
		// The tuning colours barely change with the light, so each object tunes from any side.
		float k = 0.9f + 0.12f * ndl;
		if (m == H_ICE) k *= 0.96f + 0.06f * std::sin(z * 46.0f);   // the curtains' folds
		if (m == H_JUNGLE) k *= 0.9f + 0.1f * Grain(x * 3.0f + z, y, 80.0f);
		set(c, k);
		return;
	}
	if (m == WHITE || m == SHADE_GLOW) {
		float k = 0.95f + 0.05f * ndl;
		if (h.nx != 0.0f && x < -RX + 0.1f && y < WY0 - 0.07f && y > WY0 - 0.59f) {
			// The radiator's fins.
			k *= (std::fmod(z + 10.0f, 0.075f) < 0.012f) ? 0.85f : 1.0f;
		}
		set(c, k);
		return;
	}
	set(c, 0.65f + 0.45f * ndl);
}

// Ink or paper of a hidden symbol at a surface point, if there is one there.
bool SymbolAt(const Scene &s, const Hit &h, float x, float y, float z, float *r, float *g, float *b) {
	for (int i = 0; i < 6; i++) {
		const Symbol &sy = SYMBOLS[i];
		const float n = sy.axis == 0 ? h.nx : h.nz;
		if (n * sy.sign < 0.5f) continue;
		const float d = sy.axis == 0 ? x - sy.cx : z - sy.cz;
		if (std::fabs(d) > 0.03f) continue;
		// u across (to the viewer's right), v down.
		const float u = sy.axis == 0 ? (z - sy.cz) * -sy.sign : (x - sy.cx) * sy.sign;
		const float v = sy.cy - y;
		const float paper = sy.ink ? sy.half : sy.half * 1.18f;
		if (std::fabs(u) > paper || std::fabs(v) > paper) continue;
		const int px = (int)((u / sy.half * 0.5f + 0.5f) * 32.0f), py = (int)((v / sy.half * 0.5f + 0.5f) * 32.0f);
		float lum = 255.0f;
		if (px >= 0 && px < 32 && py >= 0 && py < 32) {
			if (!s.symbolPix[i].empty()) {
				lum = s.symbolPix[i][py * 32 + px];
			} else {
				// Without the game's picture, a plain stand-in: a ring with a dot.
				const float cx = px - 15.5f, cy = py - 15.5f, rr = std::sqrt(cx * cx + cy * cy);
				lum = (std::fabs(rr - 11.0f) < 2.0f || rr < 3.0f) ? 0.0f : 255.0f;
			}
		}
		if (sy.ink) {
			// Soot straight on the surface: only the dark parts show.
			const float k = 0.25f + 0.75f * lum / 255.0f;
			*r *= k; *g *= k; *b *= k;
		} else {
			const float k = 0.08f + 0.92f * lum / 255.0f;
			*r = 240 * k; *g = 238 * k; *b = 232 * k;
		}
		return true;
	}
	return false;
}

}  // namespace room

// Which room the camera shows (the living room unless the old room's device is chosen).
std::atomic<bool> g_livingRoom{ true };
// The hidden symbol the camera is aimed at (the game's logo id + 1), or 0.
std::atomic<uint32_t> g_symbolSeen{ 0 };

void ShadeLiving(const Frame &f, float dx, float dy, float dz, uint8_t *rgb) {
	const room::Scene &s = room::BuildScene();
	room::Hit h;
	room::Trace(s, f.px, f.py, f.pz, dx, dy, dz, &h);
	const float x = f.px + dx * h.t, y = f.py + dy * h.t, z = f.pz + dz * h.t;
	float r = 0, g = 0, b = 0;
	if (h.kind == 7) {
		const float cx = x / CARD_HALF, cz = z / CARD_HALF;
		if (!room::CardStyled(cx, cz, &r, &g, &b)) {
			room::Surface(h, x, y, z, &r, &g, &b);
		}
		// The hand's shadow, as in the old room.
		if (f.shadow && f.hand && f.hy > 0.0f) {
			const float sx = x - f.hy * 0.3f, sz = z + f.hy * 0.8f;
			if (f.barrier ? OnBarrierHand(f, sx, sz) : OnHand(f, sx, sz)) {
				r *= 0.35f; g *= 0.35f; b *= 0.35f;
			}
		}
	} else {
		room::Surface(h, x, y, z, &r, &g, &b);
		room::SymbolAt(s, h, x, y, z, &r, &g, &b);
	}
	rgb[0] = (uint8_t)std::clamp(r, 0.0f, 255.0f);
	rgb[1] = (uint8_t)std::clamp(g, 0.0f, 255.0f);
	rgb[2] = (uint8_t)std::clamp(b, 0.0f, 255.0f);
}

// The hidden symbol near the middle of the picture, close enough to make out, facing the camera and
// in plain view: its logo id + 1, else 0.
uint32_t SymbolInView(float px, float py, float pz, float fx, float fy, float fz, float tanH) {
	const room::Scene &s = room::BuildScene();
	for (int i = 0; i < 6; i++) {
		const room::Symbol &sy = room::SYMBOLS[i];
		const float vx = sy.cx - px, vy = sy.cy - py, vz = sy.cz - pz;
		const float d = std::sqrt(vx * vx + vy * vy + vz * vz);
		if (d < 0.05f) continue;
		const float ux = vx / d, uy = vy / d, uz = vz / d;
		// Within about 7 degrees of the middle.
		if (ux * fx + uy * fy + uz * fz < 0.9925f) continue;
		// Facing the camera.
		const float n = sy.axis == 0 ? ux : uz;
		if (-n * sy.sign < 0.3f) continue;
		// At least a twentieth of the picture's width.
		if (2.0f * sy.half / (2.0f * d * tanH) < 0.05f) continue;
		// Nothing in the way.
		room::Hit h;
		room::Trace(s, px, py, pz, ux, uy, uz, &h);
		if (std::fabs(h.t - d) > 0.04f) continue;
		return (uint32_t)i + 1;
	}
	return 0;
}

void Shade(const Frame &f, float dx, float dy, float dz, uint8_t *rgb) {
	float r = 0, g = 0, b = 0;
	if (f.hand && dy < 0.0f) {
		const float t = (f.hy - f.py) / dy;
		if (t > 0.0f) {
			const float x = f.px + dx * t, z = f.pz + dz * t;
			if (f.barrier ? OnBarrierHand(f, x, z) : f.openHand ? OnOpenHand(f, x, z) : OnHand(f, x, z)) {
				const float gr = 0.9f + 0.1f * Grain(x, z, 300.0f);
				const float k = gr * f.handShade;
				rgb[0] = (uint8_t)std::clamp(222 * k, 0.0f, 255.0f);
				rgb[1] = (uint8_t)std::clamp(170 * k, 0.0f, 255.0f);
				rgb[2] = (uint8_t)std::clamp(138 * k, 0.0f, 255.0f);
				return;
			}
		}
	}

	if (f.living) {
		ShadeLiving(f, dx, dy, dz, rgb);
		return;
	}

	// Nearest surface along the ray: the table top, the floor, the walls or the ceiling.
	float tWall = 1e9f;
	if (dx > 0) tWall = std::min(tWall, (ROOM_HALF - f.px) / dx);
	if (dx < 0) tWall = std::min(tWall, (-ROOM_HALF - f.px) / dx);
	if (dz > 0) tWall = std::min(tWall, (ROOM_HALF - f.pz) / dz);
	if (dz < 0) tWall = std::min(tWall, (-ROOM_HALF - f.pz) / dz);
	const float tTop = dy > 0.0f ? (ROOM_TOP - f.py) / dy : 1e9f;
	float tTable = 1e9f;
	if (dy < 0.0f) {
		const float t = -f.py / dy;
		if (std::fabs(f.px + dx * t) <= TABLE_HALF_X && std::fabs(f.pz + dz * t) <= TABLE_HALF_Z) {
			tTable = t;
		}
	}
	const float tFloor = dy < 0.0f ? (FLOOR_Y - f.py) / dy : 1e9f;
	// The table top's edge, as far as it shows below the top.
	float tSide = 1e9f;
	if (tTable == 1e9f) {
		const float planes[4][2] = { { TABLE_HALF_X, 0 }, { -TABLE_HALF_X, 0 }, { TABLE_HALF_Z, 1 }, { -TABLE_HALF_Z, 1 } };
		for (const auto &pl : planes) {
			const float o = pl[1] == 0 ? f.px : f.pz, d = pl[1] == 0 ? dx : dz;
			if (d == 0.0f) continue;
			const float t = (pl[0] - o) / d;
			if (t <= 0.0f || t >= tSide) continue;
			const float y = f.py + dy * t, a = pl[1] == 0 ? f.pz + dz * t : f.px + dx * t;
			const float half = pl[1] == 0 ? TABLE_HALF_Z : TABLE_HALF_X;
			if (y <= 0.0f && y >= -TABLE_THICK && std::fabs(a) <= half) {
				tSide = t;
			}
		}
	}

	if (tTable < tWall && tTable < tTop) {
		const float x = f.px + dx * tTable, z = f.pz + dz * tTable;
		const int c = CardSample(x / CARD_HALF, z / CARD_HALF);
		if (c == 1) {
			r = 236; g = 236; b = 230;
		} else if (c == 2) {
			r = 22; g = 22; b = 24;
		} else {
			// A wooden table top: planks running left to right, with grain and a darker rim.
			const float plank = (z + TABLE_HALF_Z) / 0.16f;
			const int plankIdx = (int)std::floor(plank);
			const float inPlank = plank - plankIdx;
			const float tone = 0.88f + 0.12f * ((Hash((uint32_t)plankIdx * 2654435761u) & 0xFF) / 255.0f);
			const float wave = z * 140.0f + 1.2f * std::sin(x * 5.0f + plankIdx) + 0.6f * std::sin(x * 17.0f);
			const float grain = 0.94f + 0.06f * std::sin(wave) + 0.04f * Grain(x * 0.2f, z, 150.0f);
			const float seam = (inPlank < 0.02f || inPlank > 0.98f) ? 0.72f : 1.0f;
			const float rim = std::min(TABLE_HALF_X - std::fabs(x), TABLE_HALF_Z - std::fabs(z)) < 0.015f ? 0.6f : 1.0f;
			const float k = tone * grain * seam * rim;
			r = 150 * k; g = 108 * k; b = 70 * k;
		}
		// The hand's shadow, from a light above and a little behind the player. Invizimals'
		// lightning attack builds its storm from how much the dark area of the picture changes
		// (TCaptureLightning, FUN_000cff34: the image processor's dark-pixel count), as a real
		// hand's moving shadow over the trap does.
		if (f.shadow && f.hand && f.hy > 0.0f) {
			const float sx = x - f.hy * 0.3f, sz = z + f.hy * 0.8f;   // it falls away from the player
			if (f.barrier ? OnBarrierHand(f, sx, sz) : OnHand(f, sx, sz)) {
				r *= 0.35f; g *= 0.35f; b *= 0.35f;
			}
		}
	} else if (tSide < tWall && tSide < tFloor) {
		r = 88; g = 60; b = 38;  // the top's edge, in shade
	} else if (tFloor < tWall && tFloor < tTop) {
		// A grey carpet under the table, in its shadow near the legs.
		const float x = f.px + dx * tFloor, z = f.pz + dz * tFloor;
		const float gr = 0.9f + 0.1f * Grain(x, z, 200.0f);
		const float under = (std::fabs(x) < TABLE_HALF_X && std::fabs(z) < TABLE_HALF_Z) ? 0.6f : 1.0f;
		r = 78 * gr * under; g = 80 * gr * under; b = 88 * gr * under;
	} else if (tTop < tWall) {
		r = g = b = 200;
	} else {
		const float x = f.px + dx * tWall, y = f.py + dy * tWall, z = f.pz + dz * tWall;
		// Ten coloured panels around the room, at eye level: one per tuning colour, 36 degrees
		// apart as seen from the card, starting straight ahead (past the card).
		const float angle = std::atan2(x, -z);
		const float slot = (angle / (2 * PI) + 1.0f) * 10.0f + 0.5f;
		const int idx = ((int)std::floor(slot)) % 10;
		const float frac = slot - std::floor(slot);
		const bool onPanel = y > 0.05f && y < 1.25f && frac > 0.06f && frac < 0.94f;
		const float gr = 0.95f + 0.05f * Grain(x + z, y, 30.0f);
		if (onPanel) {
			r = PANEL_COLORS[idx][0] * gr; g = PANEL_COLORS[idx][1] * gr; b = PANEL_COLORS[idx][2] * gr;
		} else {
			r = 212 * gr; g = 206 * gr; b = 196 * gr;
		}
	}
	rgb[0] = (uint8_t)std::clamp(r, 0.0f, 255.0f);
	rgb[1] = (uint8_t)std::clamp(g, 0.0f, 255.0f);
	rgb[2] = (uint8_t)std::clamp(b, 0.0f, 255.0f);
}

// For automated tests: PPSSPP_VCAM_SCRIPT="SECONDS:FIELD=VALUE:FIELD=VALUE...,..." sets view fields
// from those emulated seconds on (counted from this run's first frame), instead of the controls.
// Fields: look_yaw, look_pitch, tilt_yaw, tilt_pitch, twist (degrees), dist, hand (0/1), hand_x,
// hand_z (metres). Unset fields keep their last value.
bool ScriptedView(uint64_t timeUs, View *v) {
	struct Step { float t; std::vector<std::pair<std::string, float>> fields; };
	static bool parsed = false;
	static std::vector<Step> script;
	static uint64_t firstUs = 0;
	if (!parsed) {
		parsed = true;
		firstUs = timeUs;
		if (const char *env = getenv("PPSSPP_VCAM_SCRIPT")) {
			std::string str(env);
			size_t pos = 0;
			while (pos < str.size()) {
				size_t end = str.find(',', pos);
				if (end == std::string::npos) end = str.size();
				std::string item = str.substr(pos, end - pos);
				Step step{ (float)atof(item.c_str()), {} };
				size_t c = item.find(':');
				while (c != std::string::npos) {
					size_t next = item.find(':', c + 1);
					std::string kv = item.substr(c + 1, next == std::string::npos ? std::string::npos : next - c - 1);
					size_t eq = kv.find('=');
					if (eq != std::string::npos) {
						step.fields.emplace_back(kv.substr(0, eq), (float)atof(kv.c_str() + eq + 1));
					}
					c = next;
				}
				script.push_back(step);
				pos = end + 1;
			}
		}
	}
	// A live control file (for test harnesses): one line of FIELD=VALUE:FIELD=VALUE, read every frame.
	static const char *controlFile = getenv("PPSSPP_VCAM_CONTROL_FILE");
	if (controlFile) {
		if (FILE *fp = fopen(controlFile, "r")) {
			char line[512] = {};
			size_t n = fread(line, 1, sizeof(line) - 1, fp);
			fclose(fp);
			line[n] = 0;
			Step step{ 0.0f, {} };
			std::string item = std::string(":") + line;
			size_t c = item.find(':');
			while (c != std::string::npos) {
				size_t next = item.find(':', c + 1);
				std::string kv = item.substr(c + 1, next == std::string::npos ? std::string::npos : next - c - 1);
				size_t eq = kv.find('=');
				if (eq != std::string::npos) {
					step.fields.emplace_back(kv.substr(0, eq), (float)atof(kv.c_str() + eq + 1));
				}
				c = next;
			}
			script.assign(1, step);
		}
	}
	if (script.empty()) {
		return false;
	}
	const float now = (float)((timeUs - firstUs) / 1e6);
	for (const Step &step : script) {
		if (now < step.t) {
			break;
		}
		for (const auto &kv : step.fields) {
			const std::string &k = kv.first;
			const float val = kv.second;
			if (k == "look_yaw") v->lookYaw = val * DEG;
			else if (k == "look_pitch") v->lookPitch = val * DEG;
			else if (k == "tilt_yaw") v->tiltYaw = val * DEG;
			else if (k == "tilt_pitch") v->tiltPitch = val * DEG;
			else if (k == "twist") v->twist = val * DEG;
			else if (k == "dist") v->dist = val;
			else if (k == "hand") v->hand = val != 0.0f;
			else if (k == "hand_x") v->handX = val;
			else if (k == "hand_z") v->handZ = val;
			else if (k == "note") SetNote((int)val, true);
			else if (k == "whistle") Whistle(val != 0.0f);
			else if (k == "raise") Raise((int)val);
			else if (k == "tap") { static bool was = false; if (val != 0.0f && !was) Tap(); was = val != 0.0f; }
			else if (k == "aim_x") { g_aimX = val; }
			else if (k == "click") { if (val != 0.0f) PointerDown(g_pointerX.load(), g_pointerY.load()); else PointerUp(); }
			else if (k == "aim_y") { g_aimY = val; g_aimRequest = true; }
			else if (k == "ptr_x") { if (std::fabs(val - g_pointerX.load()) > 0.002f) g_pointerMovedUs = NowUs(); g_pointerX = val; g_pointerInside = true; }
			else if (k == "ptr_y") g_pointerY = val;
			else if (k == "ptr_down") {
				const bool down = val != 0.0f;
				if (down && !g_pointerDown.load()) g_pointerClicks++;
				g_pointerDown = down;
			}
		}
	}
	return true;
}

void UpdateMouseHand(View &v, float dt) {
	// The mouse hand: a quick left click slaps, holding the button tickles.
	auto startHand = [&](bool slap) {
		v.mouseHand = true;
		v.slapTime = 0.0f;
		v.lifting = false;
		v.liftTime = 0.0f;
		v.slap = slap;
	};
	const uint32_t clicks = g_pointerClicks.load();
	if (clicks != v.clicks) {
		v.clicks = clicks;
		v.pressing = true;
		v.pressTime = 0.0f;
	}
	if (v.pressing) {
		v.pressTime += dt;
		if (!g_pointerDown.load()) {
			v.pressing = false;
			if (!v.mouseHand || v.slap) {
				startHand(true);
			}
		} else if (v.pressTime >= HOLD_TO_TICKLE) {
			v.pressing = false;
			startHand(false);
		}
	}
	if (v.mouseHand) {
		v.ptrX = g_pointerX.load();
		v.ptrY = g_pointerY.load();
		const float before = v.slapTime;
		v.slapTime += dt;
		// The bang: from the moment the palm reaches the table until it starts to lift.
		if (v.slap && before < SLAP_TIME && v.slapTime >= SLAP_TIME) {
			const float left = SLAP_TIME + SLAP_HOLD - v.slapTime;
			g_slapSoundUntil = NowUs() + (int64_t)(std::max(left, 0.03f) * 1e6f);
		}
		const bool done = v.slap ? v.slapTime >= SLAP_TIME + SLAP_HOLD : !g_pointerDown.load() && v.slapTime >= SLAP_TIME;
		if (!v.lifting && done) {
			v.lifting = true;
		}
		if (v.lifting) {
			v.liftTime += dt;
			if (v.liftTime >= LIFT_TIME) {
				v.mouseHand = false;
			}
		}
	}
}

void UpdateView(uint64_t timeUs) {
	View &v = g_view;
	if (!v.valid) {
		v = View();
		v.valid = true;
		v.lastUs = timeUs;
	}
	const float dt = std::clamp((float)((double)(timeUs - v.lastUs) / 1e6), 0.0f, 0.1f);
	v.lastUs = timeUs;

	const bool wasHand = v.hand;
	if (ScriptedView(timeUs, &v)) {
		v.handTime = v.hand ? v.handTime + dt : 0.0f;
		// Test scripts can drive the mouse hand too (ptr_x, ptr_y, ptr_down).
		UpdateMouseHand(v, dt);
		return;
	}

	float sx = 0.0f, sy = 0.0f;
	__CtrlPeekAnalog(CTRL_STICK_RIGHT, &sx, &sy);
	if (std::fabs(sx) < 0.15f) sx = 0.0f;
	if (std::fabs(sy) < 0.15f) sy = 0.0f;

	auto key = [](Key k) { return g_keys[(int)k].load(); };

	v.hand = key(Key::HAND);
	if (v.hand && !wasHand) {
		// The hand comes in just in front of the card's middle.
		v.handX = 0.0f;
		v.handZ = 0.02f;
	}
	v.handTime = v.hand ? v.handTime + dt : 0.0f;

	if (v.hand) {
		// The stick moves the hand; the view stays put.
		v.handX += sx * HAND_SPEED * dt;
		v.handZ -= sy * HAND_SPEED * dt;
		const float r = std::sqrt(v.handX * v.handX + v.handZ * v.handZ);
		if (r > HAND_REACH) {
			v.handX *= HAND_REACH / r;
			v.handZ *= HAND_REACH / r;
		}
	} else {
		// The stick flies the PSP around the card, staying the same distance from it.
		const float baseElev = std::atan2(BASE_HEIGHT, BASE_BACK);
		v.tiltYaw = std::remainder(v.tiltYaw + sx * ORBIT_SPEED * dt, 2.0f * PI);
		v.tiltPitch = std::clamp(v.tiltPitch + sy * ORBIT_PITCH_SPEED * dt, 12.0f * DEG - baseElev, 88.0f * DEG - baseElev);
	}

	// The right mouse button's drag aims the camera.
	const float lookDX = g_lookDX.exchange(0) / 1e6f, lookDY = g_lookDY.exchange(0) / 1e6f;
	v.lookYaw += lookDX * LOOK_PER_SCREEN;
	v.lookPitch = std::clamp(v.lookPitch - lookDY * LOOK_PER_SCREEN, 0.0f, MAX_LOOK_UP);
	// Looking all the way back down brings the card back to the middle of the picture.
	if (!g_looking.load() && v.lookPitch < 4.0f * DEG) {
		v.lookYaw = std::remainder(v.lookYaw, 2.0f * PI) * std::max(0.0f, 1.0f - 6.0f * dt);
	}

	UpdateMouseHand(v, dt);

	v.shakeTime = key(Key::SHAKE) ? v.shakeTime + dt : 0.0f;

	const float twistTarget = (key(Key::TWIST_LEFT) ? -TWIST_MAX : 0.0f) + (key(Key::TWIST_RIGHT) ? TWIST_MAX : 0.0f);
	v.twist = Approach(v.twist, twistTarget, TWIST_SPEED * dt);
	// Each wheel step moves the PSP by a tenth.
	const int steps = g_zoomSteps.exchange(0);
	if (steps != 0) {
		v.dist = std::clamp(v.dist * std::pow(1.1f, (float)steps), DIST_MIN, DIST_MAX);
	}
	if (key(Key::CLOSER)) v.dist = std::max(DIST_MIN, v.dist - DIST_SPEED * dt);
	if (key(Key::FARTHER)) v.dist = std::min(DIST_MAX, v.dist + DIST_SPEED * dt);
}

}  // namespace

bool IsSelected() {
	// Also the default while no camera has been chosen, so a fresh install can play camera games.
	return g_Config.sCameraDevice == DEVICE_NAME || g_Config.sCameraDevice == DEVICE_NAME_OLD_ROOM || g_Config.sCameraDevice.empty();
}

void SetNote(int note, bool down) {
	if (down) {
		g_note = note;
	} else if (g_note.load() == note) {
		g_note = 0;
	}
}

void Whistle(bool down) {
	g_whistle = down;
}

void Raise(int dir) {
	g_raiseDir = dir;
}

void Tap() {
	// A short knock in the microphone, at once (no hand to come down first).
	g_slapSoundUntil = NowUs() + TAP_US;
}

void SetMicRate(int hz) {
	if (hz > 0) {
		g_micRate = hz;
	}
}

void SetKey(Key key, bool down) {
	if ((int)key >= 0 && key < Key::COUNT) {
		g_keys[(int)key] = down;
	}
}

void PointerDown(float x, float y) {
	g_pointerX = std::clamp(x, 0.0f, 1.0f);
	g_pointerY = std::clamp(y, 0.0f, 1.0f);
	g_pointerMovedUs = NowUs();
	if (NowUs() - g_gameWantsClicksUs.load() < 500000) {
		// The game takes clicks as the cross button right now: no slap.
		g_gameClicks++;
		return;
	}
	g_pointerDown = true;

	g_pointerClicks++;
}

void PointerMove(float x, float y) {
	const bool inside = x >= 0.0f && x <= 1.0f && y >= 0.0f && y <= 1.0f;
	if (inside && (std::fabs(x - g_pointerX.load()) + std::fabs(y - g_pointerY.load()) > 0.002f)) {
		g_pointerMovedUs = NowUs();
	}
	g_pointerInside = inside;
	g_pointerX = std::clamp(x, 0.0f, 1.0f);
	g_pointerY = std::clamp(y, 0.0f, 1.0f);
}

void PointerUp() {
	g_pointerDown = false;
}

void LookDown(float x, float y) {
	g_lookLastX = x;
	g_lookLastY = y;
	g_lookDownX = x;
	g_lookDownY = y;
	g_lookTravel = 0.0f;
	g_lookDownUs = NowUs();
	g_looking = true;
}

void LookMove(float x, float y) {
	if (!g_looking.load()) {
		return;
	}
	g_lookDX += (int)((x - g_lookLastX) * 1e6f);
	g_lookDY += (int)((y - g_lookLastY) * 1e6f);
	g_lookTravel += std::fabs(x - g_lookLastX) + std::fabs(y - g_lookLastY);
	g_lookLastX = x;
	g_lookLastY = y;
}

void LookUp() {
	g_looking = false;
	// A click rather than a drag: aim at that spot.
	if (g_lookTravel < 0.015f && NowUs() - g_lookDownUs < 350000) {
		g_aimX = g_lookDownX;
		g_aimY = g_lookDownY;
		g_aimRequest = true;
	}
}

void Zoom(int steps) {
	g_zoomSteps += steps;
}

// The karaoke capture draws each note as a bar at y = 232 - (Hz - 300) / 600 * 192 on the 480x272
// screen (TCaptureKaraoke, min/max_freq_to_display 300/900). Whistling with the mouse plays the note
// whose bar is nearest the pointer's height, so pointing at a bar plays it.
int NoteAtPointer() {
	const float y = g_pointerY.load() * 272.0f;
	int best = 1;
	float bestD = 1e9f;
	for (int i = 0; i < NUM_NOTES; i++) {
		const float barY = 232.0f - (float)(NOTE_HZ[i] / PITCH_SCALE - 300.0) / 600.0f * 192.0f;
		if (std::fabs(y - barY) < bestD) {
			bestD = std::fabs(y - barY);
			best = i + 1;
		}
	}
	return best;
}

bool MixSlapSound(uint8_t *samples, int sizeBytes) {
	if (!IsSelected()) {
		return false;
	}
	const bool slap = g_slapSoundUntil.load() > NowUs();
	const bool blow = g_keys[(int)Key::BLOW].load();
	const int note = g_whistle.load() ? NoteAtPointer() : g_note.load();
	if (!slap && !blow && note > 0 && note <= NUM_NOTES) {
		// A steady tone at the note's pitch, with a little of its octave, like a whistle or flute.
		// The karaoke capture finds the loudest frequency and accepts it within 100 Hz of the note.
		static double phase = 0.0;
		const double step = 2.0 * 3.14159265358979 * NOTE_HZ[note - 1] / std::max(1000, g_micRate.load());
		for (int i = 0; i + 1 < sizeBytes; i += 2) {
			phase += step;
			if (phase > 2.0 * 3.14159265358979) phase -= 2.0 * 3.14159265358979;
			const int16_t sample = (int16_t)(12000.0 * std::sin(phase) + 2500.0 * std::sin(2.0 * phase));
			samples[i] = (uint8_t)(sample & 0xFF);
			samples[i + 1] = (uint8_t)((sample >> 8) & 0xFF);
		}
		return true;
	}
	if (!slap && !blow) {
		return false;
	}
	// A loud burst of noise for a slap, steadier and quieter for blowing (wind_blow wants its
	// level over 1200).
	static uint32_t seed = 12345;
	const float level = slap ? 24000.0f : 9000.0f;
	for (int i = 0; i + 1 < sizeBytes; i += 2) {
		seed = seed * 1664525u + 1013904223u;
		const int v = (int)(((int)(seed >> 16) - 32768) / 32768.0f * level);
		const int16_t sample = (int16_t)std::clamp(v, -32767, 32767);
		samples[i] = (uint8_t)(sample & 0xFF);
		samples[i + 1] = (uint8_t)((sample >> 8) & 0xFF);
	}
	return true;
}

void Reset() {
	std::lock_guard<std::mutex> lock(g_viewMutex);
	g_view.valid = false;
}

namespace {

bool RenderNow(int width, int height, int maxSize, uint64_t timeUs, std::vector<uint8_t> *jpeg) {
	if (width <= 0 || height <= 0) {
		return false;
	}
	View v;
	{
		std::lock_guard<std::mutex> lock(g_viewMutex);
		UpdateView(timeUs);
		v = g_view;
	}

	Frame f{};
	f.living = g_Config.sCameraDevice != DEVICE_NAME_OLD_ROOM;
	g_livingRoom = f.living;
	// Where the PSP is: on a sphere around the card, leaned by the tilt control.
	// While the blocking hand is out the PSP eases back, as a player would lean it, so the whole ring
	// shows: at the default distance its near side (towards the player) is below the picture.
	static float barrierPull = 0.0f;
	static uint64_t lastPullUs = 0;
	static bool lastBarrier = false;
	{
		const float pdt = lastPullUs ? std::min(0.1f, (timeUs - lastPullUs) / 1e6f) : 0.0f;
		lastPullUs = timeUs;
		barrierPull = std::clamp(barrierPull + (lastBarrier ? 2.5f : -2.5f) * pdt, 0.0f, 1.0f);
	}
	const float pullK = barrierPull * barrierPull * (3.0f - 2.0f * barrierPull);
	const float baseDist = std::sqrt(BASE_HEIGHT * BASE_HEIGHT + BASE_BACK * BASE_BACK) *
		(v.dist + std::max(0.0f, BARRIER_DIST - v.dist) * pullK);
	float elev = std::clamp(std::atan2(BASE_HEIGHT, BASE_BACK) + v.tiltPitch, 12.0f * DEG, 88.0f * DEG);
	const float azim = v.tiltYaw;
	f.px = baseDist * std::cos(elev) * std::sin(azim);
	f.py = baseDist * std::sin(elev);
	f.pz = baseDist * std::cos(elev) * std::cos(azim);
	// Page Up / Page Down raise and lower the PSP straight up and down, still facing the card
	// (Invizimals' bird capture wants the camera within about 2 cm of the bird's height).
	static float raise = 0.0f;
	static uint64_t lastRaiseUs = 0;
	{
		const float rdt = lastRaiseUs ? std::min(0.1f, (timeUs - lastRaiseUs) / 1e6f) : 0.0f;
		lastRaiseUs = timeUs;
		raise = std::clamp(raise + g_raiseDir.load() * RAISE_SPEED * rdt, -f.py + 0.04f, 0.30f);
	}
	if (raise != 0.0f) {
		f.py += raise;
		elev = std::atan2(f.py, std::sqrt(f.px * f.px + f.pz * f.pz));
	}
	if (v.shakeTime > 0.0f) {
		// Side to side, 3 cm at 6 Hz, still facing the card. TCaptureBlock adds wall time for each
		// sudden change in the PSP's speed.
		const float s = 0.03f * std::sin(v.shakeTime * 2.0f * PI * 6.0f);
		f.px += s * std::cos(azim);
		f.pz -= s * std::sin(azim);
	}

	// Which way it points: at the card, then turned by the look controls.
	float yaw = std::atan2(-f.px, f.pz) + v.lookYaw;
	float pitch = std::min(-elev + v.lookPitch, 25.0f * DEG);
	// Aiming at a clicked spot on the table: turns to it in 0.15 s, holds 1.2 s, turns back in 0.3 s.
	static bool aiming = false;
	static float aimPX = 0.0f, aimPY = 0.0f, aimPZ = 0.0f;
	static uint64_t aimStartUs = 0;
	if (aiming) {
		const float at = (float)((double)(timeUs - aimStartUs) / 1e6);
		float k = 0.0f;
		if (at < AIM_IN) k = at / AIM_IN;
		else if (at < AIM_IN + AIM_HOLD) k = 1.0f;
		else if (at < AIM_IN + AIM_HOLD + AIM_OUT) k = 1.0f - (at - AIM_IN - AIM_HOLD) / AIM_OUT;
		else aiming = false;
		k = k * k * (3.0f - 2.0f * k);
		const float dx = aimPX - f.px, dy = aimPY - f.py, dz = aimPZ - f.pz;
		const float aimYaw = std::atan2(dx, -dz);
		const float aimPitch = std::atan2(dy, std::sqrt(dx * dx + dz * dz));
		yaw += std::remainder(aimYaw - yaw, 2.0f * PI) * k;
		pitch += (aimPitch - pitch) * k;
	}
	const float cp = std::cos(pitch), sp = std::sin(pitch), cy = std::cos(yaw), sy = std::sin(yaw);
	const float fx = sy * cp, fy = sp, fz = -cy * cp;
	// Right and up, level, then rolled by the twist.
	float rx = cy, ry = 0.0f, rz = sy;
	float ux = ry * fz - rz * fy, uy = rz * fx - rx * fz, uz = rx * fy - ry * fx;
	const float ct = std::cos(v.twist), st = std::sin(v.twist);
	const float rx2 = rx * ct + ux * st, ry2 = ry * ct + uy * st, rz2 = rz * ct + uz * st;
	ux = ux * ct - rx * st; uy = uy * ct - ry * st; uz = uz * ct - rz * st;
	rx = rx2; ry = ry2; rz = rz2;

	const float tanH = std::tan(H_FOV * 0.5f);
	const float tanV = tanH * height / width;
	g_symbolSeen = f.living ? SymbolInView(f.px, f.py, f.pz, fx, fy, fz, tanH) : 0;

	// A new aim click: the spot on the table (or the room beyond it) under the pointer.
	if (g_aimRequest.exchange(false)) {
		const float ox = (g_aimX.load() * 2.0f - 1.0f) * tanH;
		const float oy = (1.0f - g_aimY.load() * 2.0f) * tanV;
		const float dx = fx + rx * ox + ux * oy, dy = fy + ry * ox + uy * oy, dz = fz + rz * ox + uz * oy;
		const float t = dy < -0.01f ? -f.py / dy : 1.0f;
		aimPX = f.px + dx * t;
		aimPY = f.py + dy * t;
		aimPZ = f.pz + dz * t;
		aimStartUs = timeUs;
		aiming = true;
	}

	// The hand taps up and down and wiggles a little, as a hand tickling the creature would. It
	// first comes down from above, like a slap.
	f.hand = v.hand;
	f.shadow = v.hand;
	f.handShade = 1.0f;
	f.hx = v.handX + 0.018f * std::sin(v.handTime * 2.0f * PI * 4.0f);
	f.hz = v.handZ;
	f.hy = 0.022f + 0.018f * (0.5f + 0.5f * std::sin(v.handTime * 2.0f * PI * 3.0f));
	if (v.handTime < SLAP_TIME) {
		const float k = 1.0f - v.handTime / SLAP_TIME;
		f.hy += (HAND_HIGH - f.hy) * k * k;
	}
	if (v.mouseHand) {
		f.shadow = false;  // only the stick's hand casts one (the tickle must not touch the creature)
		// Speeding up as it falls, then lifting away.
		float hy;
		if (v.lifting) {
			const float k = std::min(1.0f, v.liftTime / LIFT_TIME);
			hy = HAND_LOW + (HAND_HIGH - HAND_LOW) * k;
		} else {
			const float k = std::min(1.0f, v.slapTime / SLAP_TIME);
			hy = HAND_HIGH + (HAND_LOW - HAND_HIGH) * k * k;
		}
		// A slap's palm goes where the pointer is, on the hand's own height. Rubbing puts a fingertip
		// there instead, wiggling so the spot under it keeps changing.
		// It rubs in a small circle, about 2.5 cm across, so the spot under the pointer is covered
		// even when the pointer is a little off the sparkle.
		float wiggle = 0.0f, wiggleZ = 0.0f;
		if (!v.slap) {
			hy = std::min(hy, HAND_LOW + 0.012f * (0.5f + 0.5f * std::sin(v.slapTime * 2.0f * PI * 3.0f)));
			wiggle = 0.013f * std::sin(v.slapTime * 2.0f * PI * 5.0f);
			wiggleZ = 0.011f * std::cos(v.slapTime * 2.0f * PI * 5.0f);
		}
		const float ox = (v.ptrX * 2.0f - 1.0f) * tanH;
		const float oy = (1.0f - v.ptrY * 2.0f) * tanV;
		const float dx = fx + rx * ox + ux * oy, dy = fy + ry * ox + uy * oy, dz = fz + rz * ox + uz * oy;
		if (dy < 0.0f && hy < f.py) {
			const float t = (hy - f.py) / dy;
			f.hand = true;
			f.openHand = v.slap;
			if (!v.slap) {
				// Invizimals' tickle capture (TCaptureHandActivity) wants its 20 pixel patch on the
				// sparkle to differ from the last frame on every frame: the fingertip's shade
				// alternates, so it does even at the ends of its wiggle.
				f.handShade = ((int)(v.slapTime * 30.0f) & 1) ? 0.8f : 1.0f;
				f.radial = true;
				f.shadow = false;
			}
			f.hx = std::clamp(f.px + dx * t + wiggle, -MOUSE_REACH, MOUSE_REACH);
			f.hz = std::clamp(f.pz + dz * t + wiggleZ, -MOUSE_REACH, MOUSE_REACH);
			f.hy = hy;
		}
	}
	// Far enough out, the pointing hand (stick or held mouse button) lies down along the ring to
	// block a charge. It rests still on the table, so the line under it stays covered.
	if (f.hand && !f.openHand) {
		const float bx = v.mouseHand ? f.hx : v.handX, bz = v.mouseHand ? f.hz : v.handZ;
		const float r = std::sqrt(bx * bx + bz * bz);
		if (r > BARRIER_START) {
			const float rr = std::max(r, BARRIER_MIN_R);
			f.barrier = true;
			f.hx = bx * rr / r;
			f.hz = bz * rr / r;
			f.hy = std::min(f.hy, HAND_LOW);
			f.handShade = 1.0f;
		}
	}
	lastBarrier = f.barrier;

	std::vector<uint8_t> rgb(width * height * 3);
	const uint32_t frameSeed = (uint32_t)(timeUs / 33333);
	for (int py = 0; py < height; py++) {
		for (int px = 0; px < width; px++) {
			int acc[3] = {};
			// 2x2 supersampling keeps the card's edges clean, like a real lens.
			for (int s = 0; s < 4; s++) {
				const float ox = ((px + 0.25f + 0.5f * (s & 1)) / width * 2.0f - 1.0f) * tanH;
				const float oy = (1.0f - (py + 0.25f + 0.5f * (s >> 1)) / height * 2.0f) * tanV;
				uint8_t c[3];
				Shade(f, fx + rx * ox + ux * oy, fy + ry * ox + uy * oy, fz + rz * ox + uz * oy, c);
				acc[0] += c[0]; acc[1] += c[1]; acc[2] += c[2];
			}
			// A little sensor noise that changes every frame, as a real camera has.
			const float n = ((Hash(px * 7919u + py * 104729u + frameSeed * 2654435761u) & 0xFF) / 255.0f - 0.5f) * 6.0f;
			uint8_t *o = &rgb[(py * width + px) * 3];
			for (int k = 0; k < 3; k++) {
				o[k] = (uint8_t)std::clamp(acc[k] / 4.0f + n, 0.0f, 255.0f);
			}
		}
	}

	jpeg->resize(width * height * 3 + 1024);
	const int size = Camera::encodeToFit(maxSize, [&](int quality) {
		jpge::params params;
		params.m_quality = quality;
		params.m_subsampling = jpge::H2V1;
		int outSize = (int)jpeg->size();
		return jpge::compress_image_to_jpeg_file_in_memory(jpeg->data(), outSize, width, height, 3, rgb.data(), params) ? outSize : -1;
	});
	if (size <= 0 || size > maxSize) {
		jpeg->clear();
		return false;
	}
	jpeg->resize(size);
	return true;
}

// Frames are drawn on a worker thread, at most CAMERA_FPS a second, and reads take the latest one,
// so the game doesn't wait for the drawing however often it reads.
constexpr int CAMERA_FPS = 30;

struct Cache {
	int width = 0, height = 0, maxSize = 0;
	std::vector<uint8_t> jpeg;
	// The latest request, for the worker.
	uint64_t wantedUs = 0;
	bool wanted = false;
	bool workerRunning = false;
};

std::mutex &g_cacheMutex = *new std::mutex();
std::condition_variable &g_cacheCond = *new std::condition_variable();
Cache &g_cache = *new Cache();

void WorkerLoop() {
	auto next = std::chrono::steady_clock::now();
	for (;;) {
		int w, h, maxSize;
		uint64_t timeUs;
		{
			std::unique_lock<std::mutex> lock(g_cacheMutex);
			g_cacheCond.wait(lock, [] { return g_cache.wanted; });
			g_cache.wanted = false;
			w = g_cache.width; h = g_cache.height; maxSize = g_cache.maxSize; timeUs = g_cache.wantedUs;
		}
		std::vector<uint8_t> jpeg;
		if (RenderNow(w, h, maxSize, timeUs, &jpeg)) {
			std::lock_guard<std::mutex> lock(g_cacheMutex);
			if (g_cache.width == w && g_cache.height == h && g_cache.maxSize == maxSize) {
				g_cache.jpeg = std::move(jpeg);
			}
		}
		next += std::chrono::microseconds(1000000 / CAMERA_FPS);
		const auto now = std::chrono::steady_clock::now();
		if (next < now) {
			next = now;
		}
		std::this_thread::sleep_until(next);
	}
}

}  // namespace

// Tells the Invizimals mod where the pointer is, if its EBOOT has the mailbox (480x272 pixels).
static void WritePointerMailbox() {
	if (!Memory::IsValidRange(POINTER_MAILBOX, 0x30) || Memory::ReadUnchecked_U32(POINTER_MAILBOX) != POINTER_MAILBOX_MAGIC) {
		return;
	}
	const bool active = g_pointerInside.load() && NowUs() - g_pointerMovedUs.load() < POINTER_ACTIVE_US;
	Memory::WriteUnchecked_Float(g_pointerX.load() * 480.0f, POINTER_MAILBOX + 4);
	Memory::WriteUnchecked_Float(g_pointerY.load() * 272.0f, POINTER_MAILBOX + 8);
	Memory::WriteUnchecked_U32(active ? 1 : 0, POINTER_MAILBOX + 12);
	Memory::WriteUnchecked_U32(g_gameClicks.load(), CLICKS_SENT);
	Memory::WriteUnchecked_U32(g_symbolSeen.load(), SYMBOL_SEEN);
	static uint32_t lastBeat = 0;
	const uint32_t beat = Memory::ReadUnchecked_U32(GAME_HEARTBEAT);
	if (beat != lastBeat) {
		lastBeat = beat;
		g_gameWantsClicksUs = NowUs();
	}
}

bool RenderFrame(int width, int height, int maxSize, uint64_t timeUs, std::vector<uint8_t> *jpeg) {
	if (width <= 0 || height <= 0) {
		return false;
	}
	WritePointerMailbox();
	{
		std::lock_guard<std::mutex> lock(g_cacheMutex);
		if (g_cache.width == width && g_cache.height == height && g_cache.maxSize == maxSize && !g_cache.jpeg.empty()) {
			*jpeg = g_cache.jpeg;
			g_cache.wantedUs = timeUs;
			g_cache.wanted = true;
			g_cacheCond.notify_one();
			return true;
		}
	}
	// A new size: draw the first frame here, then let the worker keep it up to date.
	if (!RenderNow(width, height, maxSize, timeUs, jpeg)) {
		return false;
	}
	std::lock_guard<std::mutex> lock(g_cacheMutex);
	g_cache.width = width;
	g_cache.height = height;
	g_cache.maxSize = maxSize;
	g_cache.jpeg = *jpeg;
	if (!g_cache.workerRunning) {
		g_cache.workerRunning = true;
		std::thread(WorkerLoop).detach();
	}
	return true;
}

}  // namespace VirtualCamera
