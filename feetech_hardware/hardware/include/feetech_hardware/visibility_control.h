#ifndef FEETECH_HARDWARE__VISIBILITY_CONTROL_H_
#define FEETECH_HARDWARE__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define FEETECH_HARDWARE_EXPORT __attribute__((dllexport))
    #define FEETECH_HARDWARE_IMPORT __attribute__((dllimport))
  #else
    #define FEETECH_HARDWARE_EXPORT __declspec(dllexport)
    #define FEETECH_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef FEETECH_HARDWARE_BUILDING_DLL
    #define FEETECH_HARDWARE_PUBLIC FEETECH_HARDWARE_EXPORT
  #else
    #define FEETECH_HARDWARE_PUBLIC FEETECH_HARDWARE_IMPORT
  #endif
  #define FEETECH_HARDWARE_PUBLIC_TYPE FEETECH_HARDWARE_PUBLIC
  #define FEETECH_HARDWARE_LOCAL
#else
  #define FEETECH_HARDWARE_EXPORT __attribute__((visibility("default")))
  #define FEETECH_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define FEETECH_HARDWARE_PUBLIC __attribute__((visibility("default")))
    #define FEETECH_HARDWARE_LOCAL  __attribute__((visibility("hidden")))
  #else
    #define FEETECH_HARDWARE_PUBLIC
    #define FEETECH_HARDWARE_LOCAL
  #endif
  #define FEETECH_HARDWARE_PUBLIC_TYPE
#endif

#endif  // FEETECH_HARDWARE__VISIBILITY_CONTROL_H_
