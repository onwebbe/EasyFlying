#ifndef MSP_PROFILE_H
#define MSP_PROFILE_H

/**
 * MSP flavor 编译期二选一 (Betaflight vs INAV)
 * 90% cmd 共用 handler, 只有身份字符串和 BOX 名字差异
 */

#if defined(MSP_FLAVOR_BTFL)
    #define MSP_FC_VARIANT_STR  "BTFL"
    #define MSP_FC_VERSION_MAJ  4
    #define MSP_FC_VERSION_MIN  3
    #define MSP_FC_VERSION_PAT  0
    #define MSP_API_PROTOCOL    0
    #define MSP_API_MAJOR       1
    #define MSP_API_MINOR       44
    // 注: 不能用 1.46 (BF 4.5), Configurator 会走 MSP2_GET_TEXT (V2 协议)
    //     获取 BUILD_KEY / CRAFT_NAME, 本固件只实现 V1. 用 1.44 (BF 4.3) 让
    //     processBuildConfiguration() 跳过, processCraftName() 走 V1 MSP_NAME.
    #define MSP_BOXNAMES_STR    "ARM;ANGLE;HORIZON;FAILSAFE;"
    #define MSP_BOXIDS_BYTES    "\x00\x01\x02\x1B"
    #define MSP_BOXIDS_LEN      4
#elif defined(MSP_FLAVOR_INAV)
    #define MSP_FC_VARIANT_STR  "INAV"
    #define MSP_FC_VERSION_MAJ  7
    #define MSP_FC_VERSION_MIN  0
    #define MSP_FC_VERSION_PAT  0
    #define MSP_API_PROTOCOL    0
    #define MSP_API_MAJOR       2
    #define MSP_API_MINOR       5
    #define MSP_BOXNAMES_STR    "ARM;ANGLE;HORIZON;NAV ALTHOLD;FAILSAFE;"
    #define MSP_BOXIDS_BYTES    "\x00\x01\x02\x03\x1B"
    #define MSP_BOXIDS_LEN      5
#else
    #error "Must define MSP_FLAVOR_BTFL or MSP_FLAVOR_INAV"
#endif

#endif // MSP_PROFILE_H
