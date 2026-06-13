// PtStatic.cpp : 定义控制台应用程序的入口点。
//

#include "stdafx.h"
#include "math.h"

// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：PT静态FIFO运动示例
// 测试平台：网络型运动控制器
// 测试环境：Windows
// 测试流程：
//           （1）初始化控制器
//           （2）规划运动
//           （3）运动完成，关闭控制器
// 注意事项：
//           （1）本例程使用的“例程专用.xml”、“例程专用.cfg”，仅用于本例程
//           （2）实际使用时，需要使用MotionStudio生成网络配置xml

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
short CommandHandler(char* command, short error)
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
    printf("Init Mc Config Success !\n");

    return rtn;
}

int _tmain(int argc, _TCHAR* argv[])
{
    short rtn;                         // 指令返回值
    short core;                        // 需要执行例程的运动控制器核号
    short axis;                        // 需要初始化的轴起始索引号
    short axisCount;                   // 需要初始化的轴数量，从轴起始索引号开始算起
    double prfPos;                     // 实时读取的规划位置
    long axisSts;                      // 轴状态
    short space;                       // PT FIFO空间剩余数量
    short ptFifo = 0;
    double pos = 0;
    long time = 0;
    unsigned long clock;

    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    core = 1;
    axis = 1;
    axisCount = 8;
    rtn = InitMc(core,axis,axisCount);
    if ( CMD_SUCCESS != rtn )
    {
        return CommandHandler("InitMc",rtn);
    }
    
    // 轴上使能，如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    /*rtn = GTN_AxisOn(CORE,TRAP_MOTION_AXIS_NUMBER);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }*/

    // 将该轴设为PT运动规划模式
    rtn = GTN_PrfPt(core,axis,PT_MODE_STATIC);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PrfPt",rtn);
    }

    // 清空PT的FIFO
    rtn = GTN_PtClear(core,axis,ptFifo);

    // 查询PT模式FIFO的剩余空间
    rtn =GTN_PtSpace(core,axis,&space,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtClear",rtn);
    }

    // 向FIFO中增加运动数据
    pos = 1024;
    time = 1024;
    rtn = GTN_PtData(core,axis, pos,time,PT_SEGMENT_NORMAL,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtClear",rtn);
    }

    // 查询PT模式FIFO的剩余空间
    rtn = GTN_PtSpace(core,axis, &space,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtSpace",rtn);
    }
    printf("GTN_PtSpace()=%d\tspace=%d\n", rtn, space);

    // 向FIFO中增加运动数据
    pos += 2048;
    time += 1024;
    rtn = GTN_PtData(core,axis,pos,time,PT_SEGMENT_NORMAL,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtData",rtn);
    }

    // 查询PT模式FIFO的剩余空间
    rtn = GTN_PtSpace(core,axis, &space,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtClear",rtn);
    }
    printf("GTN_PtSpace()=%d\tspace=%d\n", rtn, space);

    // 向FIFO中增加运动数据
    pos += 1024;
    time += 1024;
    rtn = GTN_PtData(core,axis, pos,time,PT_SEGMENT_NORMAL,ptFifo);
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtClear",rtn);
    }

    // 启动PT运动
    rtn = GTN_PtStart(core,1<<(axis-1));
    if(CMD_SUCCESS != rtn)
    {
        CommandHandler("GTN_PtClear",rtn);
    }

    // 读取轴运动状态
    axisCount = 1;
    do
    {
        // 读取轴的状态
        rtn = GTN_GetSts(core,axis,&axisSts,axisCount,&clock);
        if(0 != rtn)
        {
            CommandHandler("GTN_GetSts",rtn);
        }
        // 读取轴的规划位置
        rtn =  GTN_GetPrfPos(core,axis,&prfPos,axisCount,&clock);
        if(0 != rtn)
        {
            CommandHandler("GTN_GetPrfPos",rtn);
        }

        //打印运动轴的状态及其规划位置值
        printf("轴Axis  %d ,轴状态sts=0x%-10lx 规划位置prfPos=%-10.1lf \r", axis,axisSts,prfPos);

        // 规划器处于运动状态时bit10为1
    }while( 0x400 == (axisSts & 0x400) ); // 规划到位后退出循环

    // 轴规划完成后，下使能(默认代码屏蔽，接实际电机时才调用)
    // 轴下使能，如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    /*rtn = GTN_AxisOff(CORE,TRAP_MOTION_AXIS_NUMBER);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOff", rtn);
    }*/

    // 关闭控制器
    rtn = GTN_Close();
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_Close",rtn);
    }

    printf("\nPress Any Key To Exit !\n");
    getchar();

    return 0;
}

