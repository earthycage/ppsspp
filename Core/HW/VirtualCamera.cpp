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

#include "Core/HW/VirtualCamera.h"
#include "Core/Config.h"
#include "Core/HLE/sceCtrl.h"
#include "Core/HLE/sceUsbCam.h"
#include "Core/MemMap.h"
#include "ext/jpge/jpge.h"

namespace VirtualCamera {

const char *const DEVICE_NAME = "Virtual camera (AR trap card)";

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
// The Invizimals mods' mailbox for the pointer (their EBOOT patches put it in the module, loaded at
// 0x08804000, with a magic word): sparks under a moving pointer are picked up. Invizimals has it at
// 0x81700, Shadow Zone at 0x239600; whichever holds the magic word is used.
constexpr uint32_t POINTER_MAILBOXES[] = { 0x08804000 + 0x81700, 0x08804000 + 0x239600 };
constexpr uint32_t POINTER_MAILBOX_MAGIC = 0x4b525053;  // 'SPRK'
constexpr int64_t POINTER_ACTIVE_US = 1500000;
// Its click mailbox: the mod counts up a heartbeat while it takes clicks as presses of the cross
// button (Fire Assault's markers); left clicks then go to it as clicks instead of slapping.
constexpr uint32_t CLICKS_SENT = 0x20, GAME_HEARTBEAT = 0x28;  // offsets in the mailbox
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
	return g_Config.sCameraDevice == DEVICE_NAME || g_Config.sCameraDevice.empty();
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
	uint32_t POINTER_MAILBOX = 0;
	for (uint32_t a : POINTER_MAILBOXES) {
		if (Memory::IsValidRange(a, 0x30) && Memory::ReadUnchecked_U32(a) == POINTER_MAILBOX_MAGIC) {
			POINTER_MAILBOX = a;
			break;
		}
	}
	if (!POINTER_MAILBOX) {
		return;
	}
	const bool active = g_pointerInside.load() && NowUs() - g_pointerMovedUs.load() < POINTER_ACTIVE_US;
	Memory::WriteUnchecked_Float(g_pointerX.load() * 480.0f, POINTER_MAILBOX + 4);
	Memory::WriteUnchecked_Float(g_pointerY.load() * 272.0f, POINTER_MAILBOX + 8);
	Memory::WriteUnchecked_U32(active ? 1 : 0, POINTER_MAILBOX + 12);
	Memory::WriteUnchecked_U32(g_gameClicks.load(), POINTER_MAILBOX + CLICKS_SENT);
	static uint32_t lastBeat = 0;
	const uint32_t beat = Memory::ReadUnchecked_U32(POINTER_MAILBOX + GAME_HEARTBEAT);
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
