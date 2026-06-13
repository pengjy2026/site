
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：交叉误差补偿示例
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

int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    long compPos[] = { 0,50,200,250,0 };         //正向补偿表
    long compNeg[] = { 0,50,200,250,0 };         //负向补偿表
    short count;
    short refAxis;                               // 补偿参考轴
    refAxis = 2;
    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    axis = 1;                                    // 补偿轴序号
    axisCount = 2;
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
    count = sizeof(compPos) / sizeof(long);
    // 设置交叉误差补偿参数
    rtn = GTN_SetLeadScrewCrossComp(/*核号*/core, 
        /*补偿轴索引*/axis,
        /*补偿表点数*/count, 
        /*补偿区间起点*/0, /*补偿区间长度*/40000,
        /*正向运动补偿表*/compPos, /*负向运动补偿表*/compNeg, 
        /*参考轴索引*/refAxis);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetLeadScrewCrossComp", rtn);
    }
    // 启动交叉补偿
    rtn = GTN_EnableLeadScrewCrossComp(core, axis,1);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_EnableLeadScrewCrossComp", rtn);
    }
    // 补偿轴点位运动
    rtn= GTN_PrfTrap(core,axis);                 // 设置点位运动模式
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_PrfTrap", rtn);
    }
    TTrapPrm trapPrm;                            // 点位运动参数
    rtn = GTN_GetTrapPrm(core, axis, &trapPrm);  // 读取点位运动参数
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
    rtn = GTN_SetTrapPrm(core, refAxis, &trapPrm);  // 设置点位运动参数
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetTrapPrm", rtn);
    }
    rtn = GTN_SetVel(core, refAxis, vel);           // 设置速度参数
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetVel", rtn);
    }
    rtn = GTN_SetPos(core, refAxis, 10000);         // 设置点位运动目标位置
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetPos", rtn);
    }
    rtn = GTN_Update(core, 1 << (refAxis - 1));     // 启动点位运动
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_Update", rtn);
    }


    long sts;                                    // 轴状态
    double pitchError;                           // 螺距误差补偿值
    double crossError;                           // 交叉补偿值
    double backlashError;                        // 反向间隙补偿值
    double encPos;                               // 编码器位置值
    double prfPos;                               // 规划位置值

    // 参考轴refAxis到达10000时，补偿轴profile的补偿值为crossError = 49.999908447265625
    do
    {
        // 读取轴状态
        rtn = GTN_GetSts(core, refAxis, &sts);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetSts", rtn);
        }
        // 运动过程中读取补偿值
        rtn = GTN_GetCompensate(core, axis, &pitchError, &crossError, &backlashError, &encPos, &prfPos);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetCompensate", rtn);
        }
        printf("axis = %d, compenValue = %lf, encPos = %lf, prfPos = %lf\r",axis,crossError,encPos,prfPos);
    } while (0 != (sts & 0x400));

    printf("\n");

    rtn = GTN_SetPos(core, refAxis, 20000);         // 设置点位运动目标位置
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetPos", rtn);
    }
    rtn = GTN_Update(core, 1 << (refAxis - 1));     // 启动点位运动
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_Update", rtn);
    }
    // 参考轴refAxis到达20000时，补偿轴的补偿值为199.99974060058594
    do
    {
        // 读取轴状态
        rtn = GTN_GetSts(core, refAxis, &sts);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetSts", rtn);
        }
        // 运动过程中读取补偿值
        rtn = GTN_GetCompensate(core, axis, &pitchError, &crossError, &backlashError, &encPos, &prfPos);
        if (CMD_SUCCESS != rtn)
        {
            return CommandHandler("GTN_GetCompensate", rtn);
        }
        printf("axis = %d, compenValue = %lf, encPos = %lf, prfPos = %lf\r",axis,crossError,encPos,prfPos);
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

