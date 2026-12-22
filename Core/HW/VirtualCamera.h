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

#pragma once

#include <cstdint>
#include <vector>

// A built-in stand-in for the PSP camera, for players who have no camera (or no AR card).
// It renders a small 3D room, a living room with a coffee table and an AR "trap card" on it, as seen
// from a PSP held over the table. Each of Invizimals' tuning colours is on something in the room, and
// six of its secret symbols are hidden around it. The old room (a table and coloured panels on the
// walls) is the second device in the list.
//
// Controls (all mappable in Control mapping):
//  - Right analog stick: flies the PSP around the card, all the way round and higher or lower,
//    always facing it.
//  - "Virtual camera: hand" (hold): your hand appears over the card; the right stick moves it.
//  - Mouse, over the game screen:
//    - Right button, clicked (not dragged): turns the camera to the spot under the pointer for a
//      moment, as if aiming the PSP at it: Invizimals' sparks are picked up this way.
//    - Moving it over Invizimals' sparks picks them up, with the mod's EBOOT (its pointer mailbox).
//    - In Invizimals' Fire Assault (with the mod's EBOOT) a left click on a marker counts as the
//      cross button, instead of slapping.
//    - Right button, dragged: aims the camera, to look around the room. Looking back down to the
//      card brings it back to the middle of the picture.
//    - Left click: slaps a hand down on that spot and lifts it again, with the bang a slap on the
//      table makes in the microphone (Invizimals' "crush" captures listen for that).
//    - Left button held: a wiggling fingertip under the pointer, for tickling. The "hand activity"
//      captures want movement on the sparkle beside the creature and none on its body.
//    - Wheel: moves the PSP closer to or farther from the card.
//  - "Virtual camera: tilt" (hold): kept for old mappings; the stick flies the PSP either way.
//  - "Virtual camera: twist left/right" (hold): rotates the PSP, springing back on release.
//  - "Virtual camera: closer/farther" (hold): moves the PSP towards or away from the card.
//  - "Virtual camera: blow into the microphone" (hold, N): steady noise in the microphone, for the
//    blowing captures, without a real microphone.
//  - Number keys 1-6 (hold): a whistled note in the microphone, lowest to highest (B, C, C#, E, F,
//    G), for Invizimals' singing captures.
//    - Middle button, held: whistles the note whose bar is at the pointer's height, in those captures.
//  - 7: a knock in the microphone at once, for the rhythm captures (Beatwidow, Bongorilla); a slap's
//    bang only comes when the hand lands.
//  - Page Up / Page Down (hold): raise or lower the PSP straight up and down, still facing the card.
//  - "Virtual camera: shake" (hold): shakes the PSP from side to side, which charges the wall in
//    Invizimals' blocking captures.
// Made for Invizimals, but any camera game gets a picture.
namespace VirtualCamera {

// The names the camera device list shows for it: the living room, and the old room with coloured
// panels on the walls (kept so a player can go back to it).
extern const char *const DEVICE_NAME;
extern const char *const DEVICE_NAME_OLD_ROOM;

enum class Key {
	HAND,
	TILT,
	TWIST_LEFT,
	TWIST_RIGHT,
	CLOSER,
	FARTHER,
	BLOW,
	SHAKE,
	COUNT,
};

// Whether the camera setting selects the virtual camera.
bool IsSelected();

// Renders one frame as a JPEG no bigger than maxSize. timeUs is the emulated time, which drives
// the view's movement and the sensor noise.
bool RenderFrame(int width, int height, int maxSize, uint64_t timeUs, std::vector<uint8_t> *jpeg);

// From the control mapper: one of the virtual camera keys went down or up.
void SetKey(Key key, bool down);

// From the mouse's left button, in 0..1 across and down the game screen. Released quickly it's a
// slap, which comes down and lifts again by itself; held, the fingertip stays until PointerUp().
void PointerDown(float x, float y);
void PointerMove(float x, float y);
void PointerUp();
// From the mouse's right button, in 0..1 across and down the game screen: dragging aims the camera.
void LookDown(float x, float y);
void LookMove(float x, float y);
void LookUp();

// From the mouse wheel: positive steps move the PSP away from the card.
void Zoom(int steps);

// Mixes the sound of a slap, or of blowing while that key is held, into 16-bit mono microphone samples.
// Returns whether it did. Safe to call from any thread.
bool MixSlapSound(uint8_t *samples, int sizeBytes);

// From the number keys 1..6: holds a note (lowest to highest) in the microphone while down, for
// Invizimals' singing captures.
void SetNote(int note, bool down);

// From the middle mouse button: whistles, while down, the note whose bar in Invizimals' singing
// captures is nearest the pointer's height.
void Whistle(bool down);

// From Page Up (+1) / Page Down (-1), 0 on release: raises or lowers the PSP straight up and down.
void Raise(int dir);

// From the 7 key: a short knock in the microphone at once, for the rhythm captures.
void Tap();

// The rate the game reads the microphone at, so the notes come out at the right pitch.
void SetMicRate(int hz);

// Starts the view facing the card again (on a new capture).
void Reset();

}  // namespace VirtualCamera
