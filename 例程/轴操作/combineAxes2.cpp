
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：轴叠加功能示例
// 测试平台：网络型运动控制器
// 测试环境：Windows
// 测试流程：
//           （1）初始化控制器
// 注意事项：
//           （1）本例程使用的“例程专用.xml”、“例程专用.cfg”，仅用于本例程
//           （2）实际使用时，需要使用MotionStudio生成网络配置xml

#include "stdafx.h"

// 加载固高运动控制库头文件
#include "gxn.h"
// 动态加载固高运动控制gxn.lib库
#pragma comment(lib,"gxn.lib")
/**
 * @brief 指令出错打印函数
 * @param command 打印信息字符串
 * @param error 错误码
 * @return 错误码
*/
short CommandHandler(char *command ,short error)
{
	printf("%s = %d\n", command, error);
    getchar();

    return error;
}
/**
 * @brief 初始化运动控制器（开卡 + 初始化网络拓扑 + 初始化轴）
 * @param core 需要初始化的核号，从1开始
 * @param axis 需要初始化的轴起始索引，从1开始
 * @param axisCount 需要初始化的轴数量，从起始索引axis开始计数，必须大于0
 * @return 0表示初始化成功，非0表示初始化失败
*/
short InitMc(short core,short axis,short axisCount)
{
    short rtn;
    short overTime;
    long status;

    // 打开运动控制器
    rtn = GTN_OpenCard(CHANNEL_PCIE,NULL,NULL);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_OpenCard",rtn);
    }
    printf("Open Card Success !\n");
    // 初始化网络
    // 注意：（1）“例程专用.xml”仅用于本例程
    //       （2）实际使用时，需要使用MotionStudio生成对应的网络配置文件
    // overTime：网络初始化超时时间，单位：秒
    overTime = 120;
    rtn = GTN_NetInit(NET_INIT_MODE_XML_STRICT,"例程专用.xml",overTime,&status);
    if ( 0 != rtn )
    {
        printf("status = %d\n",status);
        return CommandHandler("GTN_NetInit",rtn);
    }
    printf("Init Net Success !\n");

    // 加载配置文件到控制器
    // 注意：（1）“例程专用.cfg”仅用于本例程
    //       （2）实际使用时，需要使用MotionStudio生成对应的配置文件
    rtn = GTN_LoadConfig(core,"例程专用.cfg");
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_LoadConfig(\"例程专用.cfg\")",rtn);
    }

    // 清除轴状态
    rtn = GTN_ClrSts(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ClrSts",rtn);
    }
    // 清除位置
    rtn = GTN_ZeroPos(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ZeroPos",rtn);
    }

    printf("Init Mc Config Success !\n");

    return rtn;
}
 /**
 * @brief 设置轴叠加信息
 * @param core 核号
 * @param axis 叠加轴索引
 * @return 0表示初始化成功，非0表示初始化失败
*/
int CombineAxis(short core,short axis)
{
    short rtn;

    TAddition addtion;
    memset(&addtion,0,sizeof(addtion));
    //将第2个规划器叠加到轴1的规划器上
    addtion.type = MC_PROFILE;
    addtion.index[0] = 2;
    rtn = GTN_SetAxisAddition(core,axis,MC_PROFILE,&addtion);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetAxisAddition",rtn);
    }
    return 0;
}
int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    axis = 1;
    axisCount = 8;
    rtn = InitMc(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return rtn;
    }
    // 轴上使能，如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    /*rtn = GTN_AxisOn(core,axis);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }*/
   // 设置叠加信息
    rtn = CombineAxis(core,axis);
    if ( 0 != rtn )
    {
        return rtn;
    }
    TTrapPrm trapPrm;                                  // 点位运动参数
    // 点位运动
    for (axis = 1;axis<= axisCount;axis++)
    {
        rtn= GTN_PrfTrap(core,axis);                   // 设置点位运动模式
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_PrfTrap", rtn);
        }
        rtn = GTN_GetTrapPrm(core, axis, &trapPrm);    // 读取点位运动参数
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetTrapPrm", rtn);
        } 
        trapPrm.acc = 10;
        trapPrm.dec = 10;
        trapPrm.smoothTime = 0;
        trapPrm.velStart = 0;
        double vel;                                  // 运动速度
        vel = 10;
        rtn = GTN_SetTrapPrm(core, axis, &trapPrm);  // 设置点位运动参数
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_SetTrapPrm", rtn);
        }
        rtn = GTN_SetVel(core, axis, vel);           // 设置速度参数
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_SetVel", rtn);
        }
        rtn = GTN_SetPos(core, axis, 40000);           // 设置点位运动目标位置
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_SetPos", rtn);
        }
    }
    rtn = GTN_Update(core, 0xff);                      // 启动点位运动
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_Update", rtn);
    }
  
    long sts;                                          // 轴状态
    double axisPrfPos;                                 // 轴规划位置值
    double prfPos;                                     // 规划位置值
    axis = 1;
    do
    {
        // 读取轴状态
        rtn = GTN_GetSts(core, axis, &sts);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetSts", rtn);
        }
        rtn = GTN_GetAxisPrfPos(core,1,&axisPrfPos,1);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetAxisPrfPos", rtn);
        }
        rtn = GTN_GetPrfPos(core,1,&prfPos,1);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetPrfPos", rtn);
        }
        printf("axis = %d, axisPrfPos = %lf, prfPos = %lf\r",axis,axisPrfPos,prfPos);
    } while (0 != (sts & 0x400));

     printf("\n");

	// 关闭控制器
	rtn = GTN_Close();
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_Close",rtn);
	}

	printf("Press Any Key To Exit !\n");
    getchar();

	return 0;
}

