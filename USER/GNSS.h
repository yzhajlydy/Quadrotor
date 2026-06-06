#ifndef __GNSS_H
#define __GNSS_H

#include "includes.h"

//-----地球长半轴(m)-----//
#define WGS84_A 6378137.0f

//-----武汉本地经纬度-----//
// 114.375730,E
// 30.63170,N
// LON_COSINE_LOCAL = cos(30.63170)
#define LON_COSINE_LOCAL 0.860460f

//-----维度转cm-----//
// 欧氏距离描述球面投影,用圆柱投影
// 经度在不同区域的值不同
// 转换为cm-->1e5
#define LAT_TO_CM (2.0f * WGS84_A * PI / (360.0f * 100000.0f))
#define LON_TO_CM (2.0f * WGS84_A * LON_COSINE_LOCAL * PI / (360.0f * 100000.0f))

//-----ubx消息类型索引-----//
typedef enum _ubx_msg_Index_eTag
{
	UBX_NAV_PVT = 0,
	UBX_NAV_DOP = 1,
}ubx_msg_Index;

//-----精度估计索引-----//
enum _Accuracy_Estimate_Index_eTag
{
	HORIZONTAL,		// 水平精度
	VERTICAL,		// 垂直精度
	SPEED			// 速度精度
};

//-----DOP索引-----//
enum _DOP_Index_eTag
{
	GDOP,	// Geometric DOP
	PDOP,	// Position DOP
	TDOP,	// Time DOP
	VDOP,	// Vertical DOP
	HDOP,	// Horizontal DOP
	NDOP,	// Northing DOP
	EDOP,	// Easting DOP
	DOP_items
};

//-----UTC时间索引-----//
enum _UTC_Time_Index_eTag
{
	YEAR,
	MONTH,
	DAY,
	HOUR,
	MIN,
	SEC,
};

//-----NED方位索引-----//
enum _NED_Index_eTag
{
	NORTH,
	EAST,
	DOWN
};

//-----UTC time是否有效标志-----//
typedef union _Validity_Flags_uTag
{
	unsigned char validity_flags;
	struct
	{
		unsigned char validDate:1;		// 1为有效UTC日期
		unsigned char validTime:1;		// 1为有效UTC时间
		unsigned char fullyResolved:1;	// UTC时间全解析(无时间不确定)
	};
}Validity_Flags_Def;

//-----GNSS状态-----//
typedef enum _GNSS_Status_eTag
{
	INVALID = 0,	// 数据无效 V
	VALID = 1		// 数据有效 A
}GNSS_Status_Def;

//-----ublox header-----//
typedef struct _ublox_header_Tag
{
	uint8_t preamble1;	// 0xB5
	uint8_t preamble2;	// 0x62
	uint8_t msg_class;	// 消息类型
	uint8_t msg_id;		// 消息ID
	uint16_t length;	// 消息长度
}ublox_header_Def;

//-----GNSS模块时间、日期-----//
typedef struct _GNSS_Time_Tag
{
	uint32_t GPS_time;
	uint32_t UTC_time[6];			// YEAR
									// MONTH
									// DAY
									// HOUR
									// MIN
									// SEC
	Validity_Flags_Def UTC_flags;	// UTC时间是否有效标志
	uint32_t tAcc;					// 时间精度估计(ns)
	int32_t nano;					// 时间碎片(ns)
}GNSS_Time_Def;

//-----GNSS fixType-----//
typedef enum _GNSS_FixType_eTag
{
	NO_FIX = 0x00,
	DEAD_RECKONING_ONLY = 0x01,
	FIX_2D = 0x02,
	FIX_3D = 0x03,
	GNSS_DEAD_RECKONING = 0x04,
	TIME_ONLY_FIX = 0x05
}GNSS_FixType_Def;

//-----fix状态标志-----//
typedef union _Fix_Status_Flags_uTag
{
	unsigned char Fix_Status_Flags;
	struct
	{
		unsigned char GNSSFixOK:1;		// fix是否有效
		unsigned char diffSoln:1;		// 差分模式是否开启(DGPS)
		unsigned char psmState:3;		// 省电模式
		unsigned char HeadVehValid:1;	// 运载体航向是否有效
	};
}Fix_Status_Flags_Def;

//-----UBX-NAV-PVT-----//
// Navigation Position Velocity Time Solution
struct _ubx_nav_PVT_Tag
{
	ublox_header_Def header;	// 帧头
	GNSS_Time_Def time;			// GPS和UTC时间
	GNSS_FixType_Def fix_type;	// GNSS FIX模式
	Fix_Status_Flags_Def fix_status;	// FIX状态
	uint8_t numSVs;				// Nav solution中使用的卫星数量
	int32_t lon;				// 经度(deg)
	int32_t lat;				// 维度(deg)
	int32_t height;				// 距离椭球面的高度(mm,高程?)
	int32_t hMSL;				// 海拔高度(mm)
	uint32_t hvsAcc[3];			// 水平精度(mm),垂直精度(mm),速度精度(mm/s)
	int32_t vel_NED[3];			// NED三轴速度(mm/s)
};

//-----UBX-NAV-DOP-----//
// Dilution of precision
struct _ubx_nav_DOP_Tag
{
	ublox_header_Def header;	// 帧头
	GNSS_Time_Def time;			// GPS和UTC时间
	uint16_t DOP[7];			// Geometric DOP
								// Position DOP
								// Time DOP
								// Vertical DOP
								// Horizontal DOP
								// Northing DOP
								// Easting DOP
};

//-----GNSS数据结构-----//
struct _GNSS_Tag
{
	int32_t lon;						// 经度
	int32_t lat;						// 维度
	int32_t vel_NED[3];					// NED三轴速度(cm/s)
};

//-----外部变量------//
extern struct _GNSS_Tag GNSS;				// GNSS
extern struct _ubx_nav_PVT_Tag ubx_nav_pvt;	// NAV_PVT
extern struct _ubx_nav_DOP_Tag ubx_nav_dop;	// NAV_DOP

#endif
