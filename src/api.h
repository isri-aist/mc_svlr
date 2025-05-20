#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define MCSLVRController_DLLIMPORT __declspec(dllimport)
#  define MCSLVRController_DLLEXPORT __declspec(dllexport)
#  define MCSLVRController_DLLLOCAL
#else
// On Linux, for GCC >= 4, tag symbols using GCC extension.
#  if __GNUC__ >= 4
#    define MCSLVRController_DLLIMPORT __attribute__((visibility("default")))
#    define MCSLVRController_DLLEXPORT __attribute__((visibility("default")))
#    define MCSLVRController_DLLLOCAL __attribute__((visibility("hidden")))
#  else
// Otherwise (GCC < 4 or another compiler is used), export everything.
#    define MCSLVRController_DLLIMPORT
#    define MCSLVRController_DLLEXPORT
#    define MCSLVRController_DLLLOCAL
#  endif // __GNUC__ >= 4
#endif // defined _WIN32 || defined __CYGWIN__

#ifdef MCSLVRController_STATIC
// If one is using the library statically, get rid of
// extra information.
#  define MCSLVRController_DLLAPI
#  define MCSLVRController_LOCAL
#else
// Depending on whether one is building or using the
// library define DLLAPI to import or export.
#  ifdef MCSLVRController_EXPORTS
#    define MCSLVRController_DLLAPI MCSLVRController_DLLEXPORT
#  else
#    define MCSLVRController_DLLAPI MCSLVRController_DLLIMPORT
#  endif // MCSLVRController_EXPORTS
#  define MCSLVRController_LOCAL MCSLVRController_DLLLOCAL
#endif // MCSLVRController_STATIC