/*
 * This file is part of the MicroPython project, http://micropython.org/
 *
 * The MIT License (MIT)
 *
 * Copyright (c) 2026 gps-tracker firmware contributors
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "py/obj.h"
#include "py/runtime.h"

#include "api_audio.h"
#include "api_inc/api_inc_audio.h"

// -------
// Methods
// -------

STATIC mp_obj_t modaudio_mic_open(void) {
    // ========================================
    // Opens the microphone (voice uplink).
    // Returns:
    //     True on success.
    // ========================================
    AUDIO_MicOpen();
    return mp_const_true;
}

STATIC MP_DEFINE_CONST_FUN_OBJ_0(modaudio_mic_open_obj, modaudio_mic_open);

STATIC mp_obj_t modaudio_mic_close(void) {
    // ========================================
    // Closes the microphone.
    // Returns:
    //     True on success.
    // ========================================
    AUDIO_MicClose();
    return mp_const_true;
}

STATIC MP_DEFINE_CONST_FUN_OBJ_0(modaudio_mic_close_obj, modaudio_mic_close);

STATIC mp_obj_t modaudio_mic_set_mute(mp_obj_t flag_in) {
    // ========================================
    // Mutes/unmutes the microphone.
    // Args:
    //     flag (bool): True to mute, False to unmute;
    // Returns:
    //     True on success.
    // ========================================
    return mp_obj_new_bool(AUDIO_MicSetMute(mp_obj_is_true(flag_in)));
}

STATIC MP_DEFINE_CONST_FUN_OBJ_1(modaudio_mic_set_mute_obj, modaudio_mic_set_mute);

STATIC mp_obj_t modaudio_speaker_open(void) {
    // ========================================
    // Opens the speaker (voice downlink).
    // Returns:
    //     True on success.
    // ========================================
    AUDIO_SpeakerOpen();
    return mp_const_true;
}

STATIC MP_DEFINE_CONST_FUN_OBJ_0(modaudio_speaker_open_obj, modaudio_speaker_open);

STATIC mp_obj_t modaudio_speaker_close(void) {
    // ========================================
    // Closes the speaker.
    // Returns:
    //     True on success.
    // ========================================
    AUDIO_SpeakerClose();
    return mp_const_true;
}

STATIC MP_DEFINE_CONST_FUN_OBJ_0(modaudio_speaker_close_obj, modaudio_speaker_close);

STATIC mp_obj_t modaudio_speaker_set_volume(mp_obj_t level_in) {
    // ========================================
    // Sets the speaker volume.
    // Args:
    //     level (int): volume level, 0..15;
    // Returns:
    //     True on success.
    // ========================================
    mp_int_t level = mp_obj_get_int(level_in);
    if (level < 0 || level > 15)
        mp_raise_ValueError("Volume must be 0..15");
    return mp_obj_new_bool(AUDIO_SpeakerSetVolume((uint8_t)level));
}

STATIC MP_DEFINE_CONST_FUN_OBJ_1(modaudio_speaker_set_volume_obj, modaudio_speaker_set_volume);

STATIC mp_obj_t modaudio_set_mode(mp_obj_t mode_in) {
    // ========================================
    // Sets the audio mode (see MODE_* constants).
    // Args:
    //     mode (int): 0 earpiece, 1 handset, 2 loudspeaker;
    // Returns:
    //     True on success.
    // ========================================
    mp_int_t mode = mp_obj_get_int(mode_in);
    if (mode < 0 || mode >= AUDIO_MODE_MAX)
        mp_raise_ValueError("Mode must be one of MODE_*");
    AUDIO_SetMode((AUDIO_Mode_t)mode);
    return mp_const_true;
}

STATIC MP_DEFINE_CONST_FUN_OBJ_1(modaudio_set_mode_obj, modaudio_set_mode);

// ------------
// Module table
// ------------

STATIC const mp_map_elem_t mp_module_audio_globals_table[] = {
    { MP_OBJ_NEW_QSTR(MP_QSTR___name__), MP_OBJ_NEW_QSTR(MP_QSTR_audio) },

    { MP_OBJ_NEW_QSTR(MP_QSTR_mic_open), (mp_obj_t)&modaudio_mic_open_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_mic_close), (mp_obj_t)&modaudio_mic_close_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_mic_set_mute), (mp_obj_t)&modaudio_mic_set_mute_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_speaker_open), (mp_obj_t)&modaudio_speaker_open_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_speaker_close), (mp_obj_t)&modaudio_speaker_close_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_speaker_set_volume), (mp_obj_t)&modaudio_speaker_set_volume_obj },
    { MP_OBJ_NEW_QSTR(MP_QSTR_set_mode), (mp_obj_t)&modaudio_set_mode_obj },

    { MP_ROM_QSTR(MP_QSTR_MODE_EARPIECE), MP_ROM_INT(AUDIO_MODE_EARPIECE) },
    { MP_ROM_QSTR(MP_QSTR_MODE_HANDSET), MP_ROM_INT(AUDIO_MODE_HANDSET) },
    { MP_ROM_QSTR(MP_QSTR_MODE_LOUDSPEAKER), MP_ROM_INT(AUDIO_MODE_LOUDSPEAKER) },
};

STATIC MP_DEFINE_CONST_DICT(mp_module_audio_globals, mp_module_audio_globals_table);

const mp_obj_module_t audio_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t*)&mp_module_audio_globals,
};
