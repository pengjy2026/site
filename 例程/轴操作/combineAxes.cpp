
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：资源叠加功能示例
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
    TCombineAxes combineAxes;
    TCombineAxes combineAxes1;
    TCombineAxes combineAxes2;
    short rtn,i;
    memset(&combineAxes,0,sizeof(combineAxes));
    memset(&combineAxes1,0,sizeof(combineAxes1));
    memset(&combineAxes2,0,sizeof(combineAxes2));

    TAddition addtion;
    memset(&addtion,0,sizeof(addtion));

    for (i = 1;i<=4;i++)
    {
        // 使能4个CombineAxes
        rtn = GTN_CombineAxesOn(core,i);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_CombineAxesOn",rtn);
        }
    }

    //将4、5规划器Combine绑定到第2个叠加模块
    combineAxes.master[0] = 4;
    combineAxes.master[1] = 5;
    combineAxes.masterValueSource[0] = MC_PROFILE;
    combineAxes.masterValueSource[1] = MC_PROFILE;
    combineAxes.gearRatioNumerator[0] = 1;
    combineAxes.gearRatioDenominator[0] = 1;
    combineAxes.gearRatioNumerator[1] = 1;
    combineAxes.gearRatioDenominator[1] = 1;  
    rtn = GTN_SetCombineAxes(core,2,&combineAxes);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCombineAxes",rtn);
    }	 

    //将6、7中的规划位置Combine绑定到第3个叠加模块
    combineAxes1.master[0] = 6;
    combineAxes1.master[1] = 7;
    combineAxes1.masterValueSource[0] = MC_PROFILE;
    combineAxes1.masterValueSource[1] = MC_PROFILE;
    combineAxes1.gearRatioNumerator[0] = 1;
    combineAxes1.gearRatioDenominator[0] = 1;
    combineAxes1.gearRatioNumerator[1] = 1;
    combineAxes1.gearRatioDenominator[1] = 1;
    rtn = GTN_SetCombineAxes(core,3,&combineAxes1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCombineAxes",rtn);
    }	

    // 将2、3的叠加模块叠加到第1个叠加模块上
    combineAxes2.master[0] = 2;
    combineAxes2.master[1] = 3;
    combineAxes2.masterValueSource[0] = MC_COMBINE_AXES;
    combineAxes2.masterValueSource[1] = MC_COMBINE_AXES;
    combineAxes2.gearRatioNumerator[0] = 1;
    combineAxes2.gearRatioDenominator[0] = 1;
    combineAxes2.gearRatioNumerator[1] = 1;
    combineAxes2.gearRatioDenominator[1] = 1;
    rtn = GTN_SetCombineAxes(core,1,&combineAxes2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCombineAxes",rtn);
    }
    //将第1个叠加模块MC_Combine_AXES信息绑定到轴1规划上，其中轴1的MC_Combine_Axes包含1、4、5、6、7等5个规划器位置信息
    addtion.type = MC_COMBINE_AXES;
    addtion.index[0] = 1;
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

