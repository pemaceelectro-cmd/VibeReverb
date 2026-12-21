// VibeReverb plug-in configuration (read by iPlug2 and by the resource compiler).
#define PLUG_NAME "VibeReverb"
#define PLUG_MFR "VibeOrgan"
#define PLUG_VERSION_HEX 0x00010401
#define PLUG_VERSION_STR "1.4.1"
#define PLUG_UNIQUE_ID 'VbRv'
#define PLUG_MFR_ID 'VbOr'
#define PLUG_URL_STR "https://github.com/pemaceelectro-cmd/VibeReverb"
#define PLUG_EMAIL_STR ""
#define PLUG_COPYRIGHT_STR "Copyright 2026 VibeOrgan - GPL v3"
#define PLUG_CLASS_NAME VibeReverb

#define BUNDLE_NAME "VibeReverb"
#define BUNDLE_MFR "VibeOrgan"
#define BUNDLE_DOMAIN "com"

#define SHARED_RESOURCES_SUBPATH "VibeReverb"

// Mono or stereo source; stereo, 5.1 or 7.1 output (M6). A 5.1 or 7.1 input
// (an insert on a surround track) is down-mixed to a stereo source.
// The standalone app plays through a stereo device: surround formats fold down there.
#if defined(APP_API)
#define PLUG_CHANNEL_IO "1-2 2-2"
#else
#define PLUG_CHANNEL_IO "1-2 2-2 1-6 2-6 1-8 2-8 6-6 8-8"
#endif

#define PLUG_LATENCY 0
#define PLUG_TYPE 0
#define PLUG_DOES_MIDI_IN 0
#define PLUG_DOES_MIDI_OUT 0
#define PLUG_DOES_MPE 0
#define PLUG_DOES_STATE_CHUNKS 1
#define PLUG_HAS_UI 1
#define PLUG_WIDTH 900
#define PLUG_HEIGHT 650
#define PLUG_FPS 60
#define PLUG_SHARED_RESOURCES 0
#define PLUG_HOST_RESIZE 1
// Smallest *layout* size. Smaller windows are reached with the zoom (draw scale).
#define PLUG_MIN_WIDTH 800
#define PLUG_MIN_HEIGHT 600
#define PLUG_MAX_WIDTH 4096
#define PLUG_MAX_HEIGHT 3072

#define AUV2_ENTRY VibeReverb_Entry
#define AUV2_ENTRY_STR "VibeReverb_Entry"
#define AUV2_FACTORY VibeReverb_Factory
#define AUV2_VIEW_CLASS VibeReverb_View
#define AUV2_VIEW_CLASS_STR "VibeReverb_View"

#define AAX_TYPE_IDS 'VRV1', 'VRV2'
#define AAX_TYPE_IDS_AUDIOSUITE 'VRA1', 'VRA2'
#define AAX_PLUG_MFR_STR "Acme"
#define AAX_PLUG_NAME_STR "VibeReverb\nIPEF"
#define AAX_PLUG_CATEGORY_STR "Effect"
#define AAX_DOES_AUDIOSUITE 1

#define VST3_SUBCATEGORY "Fx|Reverb"

#define CLAP_MANUAL_URL "https://github.com/pemaceelectro-cmd/VibeReverb/blob/main/README.md"
#define CLAP_SUPPORT_URL "https://github.com/pemaceelectro-cmd/VibeReverb/issues"
#define CLAP_DESCRIPTION "Physically informed room reverb: image sources and feedback delay network"
#define CLAP_FEATURES "audio-effect", "reverb", "stereo", "surround"

#define APP_NUM_CHANNELS 2
#define APP_N_VECTOR_WAIT 0
#define APP_MULT 1
#define APP_COPY_AUV3 0
#define APP_SIGNAL_VECTOR_SIZE 64

#define ROBOTO_FN "Roboto-Regular.ttf"
#define ROBOTO_BOLD_FN "Roboto-Bold.ttf"
