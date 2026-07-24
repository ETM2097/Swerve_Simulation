#ifndef HOVERBOARD_HARDWARE__VISIBILITY_CONTROL_H_
#define HOVERBOARD_HARDWARE__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define HOVERBOARD_HARDWARE_EXPORT __attribute__((dllexport))
    #define HOVERBOARD_HARDWARE_IMPORT __attribute__((dllimport))
  #else
    #define HOVERBOARD_HARDWARE_EXPORT __declspec(dllexport)
    #define HOVERBOARD_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef HOVERBOARD_HARDWARE_BUILDING_DLL
    #define HOVERBOARD_HARDWARE_PUBLIC HOVERBOARD_HARDWARE_EXPORT
  #else
    #define HOVERBOARD_HARDWARE_PUBLIC HOVERBOARD_HARDWARE_IMPORT
  #endif
  #define HOVERBOARD_HARDWARE_PUBLIC_TYPE HOVERBOARD_HARDWARE_PUBLIC
  #define HOVERBOARD_HARDWARE_LOCAL
#else
  #define HOVERBOARD_HARDWARE_EXPORT __attribute__((visibility("default")))
  #define HOVERBOARD_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define HOVERBOARD_HARDWARE_PUBLIC __attribute__((visibility("default")))
    #define HOVERBOARD_HARDWARE_LOCAL  __attribute__((visibility("hidden")))
  #else
    #define HOVERBOARD_HARDWARE_PUBLIC
    #define HOVERBOARD_HARDWARE_LOCAL
  #endif
  #define HOVERBOARD_HARDWARE_PUBLIC_TYPE
#endif

#endif  // HOVERBOARD_HARDWARE__VISIBILITY_CONTROL_H_
