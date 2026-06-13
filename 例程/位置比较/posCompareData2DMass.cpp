// PosCompareLinearPro.cpp : 定义控制台应用程序的入口点。
//

#include "stdafx.h"
#include <math.h>

// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：位置比较一维LinearPro功能示例，硬件连接方式为GSN+GNM403-05
// 测试平台：网络型运动控制器
// 测试环境：Windows
// 测试流程：
//           （1）初始化控制器
//           （2）配置位置比较LinearPro功能
//           （3）轴运动，触发位置比较
//           （4）位置比较完成，关闭控制器
// 注意事项：
//           （1）本例程使用的“例程专用.xml”、“例程专用.cfg”，仅用于本例程
//           （2）实际使用时，需要使用MotionStudio生成网络配置xml
//           （3）实际使用时，必须确认网络上接了支持位置比较功能的从站！！！
//           （4）！！！GNM403-05必须是第一个站！！！
//           （4）！！！GNM403-05必须是第一个站！！！
//           （4）！！！GNM403-05必须是第一个站！！！
//           （4）！！！GNM403-05必须是第一个站！！！
//           （4）！！！GNM403-05必须是第一个站！！！
//           （4）！！！GNM403-05必须是第一个站！！！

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

/**
 * @brief 配置位置比较静态模式
 * @param core 需要配置功能的核号，从1开始
 * @param posCompareIndex 需要配置的位置比较索引，从1开始
 * @param axisX 位置比较x轴的轴号
 * @param axisY 位置比较y轴的轴号 
 * @return 0表示配置成功，非0表示配置失败
*/
short InitSetPosCompareFunction(short core,short posCompareIndex,short axisX,short axisY)
{
    short rtn;
    short station;                               // 支持波形控制功能的模块的逻辑站号
    short permit;                                // 控制权
    long startMotionSendCount;                   // 启动轴运动前，已经发送到GTM的位置比较点个数。已经发送的点数越多，越不容易跑空
    TPosCompareModeEx posCompareModeEx;
    TPosCompareLinear linear;
	TPosCompareData2D data[2000];
    long successCount;
	
    memset(&posCompareModeEx,0,sizeof(posCompareModeEx));
    memset(&linear,0,sizeof(linear));
    
    // 配置hso口控制权
    station = 1;                                 // ！！！GNM403-05必须是第一个站！！！
                                                 // ！！！GNM403-05必须是第一个站！！！
                                                 // ！！！GNM403-05必须是第一个站！！！
    permit = 0x2;                                // hso1口输出第一路位置比较
    rtn = GTN_SetTerminalPermitEx(core,station,MC_HSO,&permit,1,1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetTerminalPermitEx",rtn);
    }

    // 关闭位置比较功能
    rtn = GTN_PosCompareStop(core,posCompareIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_PosCompareStop",rtn);
    }

    // 清除位置比较数据
    rtn = GTN_PosCompareClear(core,posCompareIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_PosCompareClear",rtn);
    }

    // 设置位置比较模式及参数
    posCompareModeEx.mode = POS_COMPARE_MODE_FIFO_ABS_STATIC_SPACE_PRO;                  // 静态2000000空间fifo模式为16
    posCompareModeEx.dimension = 2;              // 静态2000000fifo模式
    posCompareModeEx.sourceMode = 1;             // 比较源：0：编码器，1：脉冲计数器，2：辅助编码器
    posCompareModeEx.source[0] = axisX;          // x轴比较源
    posCompareModeEx.source[1] = axisY;          // x轴比较源	
    posCompareModeEx.outputMode = 0;             // 输出模式，0：脉冲，1：电平，2：电平自动翻转，4：一串脉冲
    posCompareModeEx.outputPulseWidth = 100;     // 输出脉冲宽度，单位：us
                                                 // 当outputMode = 0时，每次到位输出一个脉冲，脉宽为设定值
                                                 // 当outputMode = 4时，每次到位输出“outputCounter”个脉冲，脉冲低电平时间=高电平时间=outputPulseWidth/2
                                                 // 当outputMode为其他值时时，该变量无效
    posCompareModeEx.outputCounter = 1;          // 输出脉冲个数，当outputMode = 4时有效
    posCompareModeEx.errorBand = 20;             // 误差带，单位：脉冲
    rtn = GTN_SetPosCompareMode(core,posCompareIndex,&posCompareModeEx);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetPosCompareModeEx",rtn);
    }

	rtn += GTN_PosCompareHsOn(CORE,posCompareIndex,1,500);				//开启位置比较dma传输模式每500条指令启动一次dma传输
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetPosCompareModeEx",rtn);
    }
	
	//由于DMA每次传输的空间有限需要分批次传输数据，所以例程中每次传输500个点分多次压入比较点。
    for (int i=0;i<400;i++)
    {
        for (int j=0;j<500;j++)
        {
            data[j].gpo = 0;
            data[j].hso = 0; 
            data[j].segmentNumber = 0;
            data[j].posX = (i*500+j)*10;//触发点X坐标
            data[j].posY = (i*500+j)*10;//触发点y坐标
            data[j].posY = 0;
        }
		TPosCompareStatusEx posStatus;
        GTN_PosCompareStatusEx(CORE,posCompareIndex,&posStatus);
        if (posStatus.space <500)
        {
            return;//返回错误
        }
		//每次压入500个数据点
        rtn += GTN_PosCompareData2DMass(CORE,posCompareIndex,data,&successCount,500);
		
		//压入数据后pData为空表示将DMA中的数据全部推送到控制器 若返回值为1需要继续压入操作
        rtn = GTN_PosCompareData2DMass(CORE,posCompareIndex,NULL,&successCount,0);
        while (CMD_SUCCESS != rtn)
        {
            rtn = GTN_PosCompareData2DMass(CORE,posCompareIndex,NULL,&successCount,0);
        }
    }

    // 启动位置比较功能
    rtn = GTN_PosCompareStart(core,posCompareIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_PosCompareStart",rtn);
    }

    if ( linear.count <= 128 )
    {
        startMotionSendCount = linear.interval;
    }
    else
    {
        startMotionSendCount = 128;
    }

    *pStartMotionSnedCount = startMotionSendCount;
    memcpy(pLinear,&linear,sizeof(linear));

    printf("Set PosCompare Linear Pro Function Success !\n");

    return rtn;
}


/**
 * @brief 初始化插补坐标系和前瞻
 * @param core 需要初始化的插补坐标系所在的核号，从1开始
 * @param crd 需要初始化的插补坐标系号，从1开始
 * @param fifo 需要初始化的插补坐标系缓冲区号
 * @return 0表示初始化成功，非0表示初始化失败
*/
short InitCrdAndLa(short core,short crd,short fifo)
{
    short rtn;
    short i;
    TCrdPrm crdPrm;                    // 插补坐标系参数
    EMachineMode machineMode;          // 插补坐标系机床模式
    TLookAheadParameter laPrm;         // 前瞻参数
    short motionMode;                  // 前瞻运行模式

    // 建立插补坐标系
    memset(&crdPrm,0,sizeof(crdPrm));  // 将结构体参数全部初始化为0
    crdPrm.dimension = 2;              // 二维坐标系
    crdPrm.profile[0] = CRD_AXIS_X;    // x轴，此处为规划器1为坐标系的x轴
    crdPrm.profile[1] = CRD_AXIS_Y;    // y轴，此处为规划器2为坐标系的y轴
    crdPrm.synVelMax = 500;            // 最大合成速度，单位：脉冲/ms
    crdPrm.synAccMax = 200;            // 最大合成加速度，单位：脉冲/ms^2
    crdPrm.evenTime = 0;               // 最小匀速时间，单位：ms
    crdPrm.setOriginFlag = 0;          // 坐标系原点设置标志，0：使用当前规划位置作为坐标系原点
                                       //                     1：使用crdPrm.originPos[8]中设置的位置作为坐标系原点
    rtn = GTN_SetCrdPrm(core,crd,&crdPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCrdPrm",rtn);
    }

    // 建立前瞻坐标系
    machineMode = NORMAL_THREE_AXIS;   // 标准三轴机床模式
    rtn = GTN_SetupLookAheadCrd(core,crd,machineMode);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetupLookAheadCrd",rtn);
    }

    // 初始化前瞻参数
    memset(&laPrm,0,sizeof(laPrm));    // 将结构体参数全部初始化为0
    laPrm.lookAheadNum = 200;          // 前瞻段数，前瞻工作区每攒够当前数量的运动段就会进行一次预处理，输出处理后的数据
    laPrm.time = 0.001;                // 时间常数，单位：ms
    laPrm.radiusRatio = 1.5;           // 曲率限制调节系数
    for (i=0;i<8;++i)                  // 数据索引，i=0表示x轴，i=1表示y轴，i=7表示w轴
    {
        laPrm.vMax[i] = 500;           // 当前轴最大速度限制，单位：mm/s
        laPrm.aMax[i] = 2000;          // 当前轴最大加速度限制，单位：mm/s^2
        laPrm.DVMax[i] = 300;          // 当前轴在时间常数内最大速度变化量
        laPrm.scale[i] = 1000;         // 当前轴当量，单位：脉冲/mm
        laPrm.axisRelation[i] = i+1;   // 一般按此配置，无需修改
    }
    motionMode = 0;                    // 保留参数，必须为0
                                       // TPreStartPos为保留参数，必须为NULL
    rtn = GTN_InitLookAheadEx(core,crd,&laPrm,fifo,motionMode,NULL);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_InitLookAheadEx",rtn);
    }

    // 清空插补缓冲区
    rtn = GTN_CrdClear(core,crd,fifo);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdClear",rtn);
    }

    printf("Init Crd And La Success !\n");

    return 0;
}

/**
 * @brief 获取插补运动状态
 * @param core 插补坐标系所在的核号
 * @param crd 插补坐标系号
 * @param fifo 插补坐标系缓存区号
 * @param posCompareIndex 位置比较索引
 * @param pCrdRun 插补坐标系运动状态变量指针
 * @return 0表示获取插补运动状态成功，非0表示获取插补运动状态出错
*/
short GetMotionInfo(short core,short crd,short fifo,short posCompareIndex,short *pCrdRun)
{
    short rtn;
    long crdExecuteSegNum;             // 插补已经执行的段数
    long crdRemainder;                 // 插补剩余未执行段数
    short axis;
    long sts[2];                       // 轴状态
    double crdPos[8];                  // 插补规划位置
    TPosCompareStatus posCmpStatus;    // 位置比较状态

    axis = 1;
    // 运动过程中读取当前状态
    rtn = GTN_CrdStatus(core,crd,pCrdRun,&crdExecuteSegNum,fifo);
    rtn += GTN_GetCrdPos(core,crd,&crdPos[0]);
    rtn += GTN_PosCompareStatus(core,posCompareIndex,&posCmpStatus);
    rtn += GTN_GetSts(core,axis,&sts[0],2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdStatus",rtn);
    }

    if ( 0x400 == (sts[0]&0x400) )
    {
        *pCrdRun = 1;
    }

    if ( 0x400 == (sts[1]&0x400) )
    {
        *pCrdRun = 1;
    }

    printf("crdRun:%d, crdExecuteSegNum:%d, xPos:%.3lf, yPos:%.3lf, posComparePulseCount:%d \r",
        *pCrdRun,crdExecuteSegNum,crdPos[0],crdPos[1],posCmpStatus.pulseCount);

    if ( 0 == *pCrdRun )
    {
        rtn = GTN_GetRemainderSegNum(core,crd,&crdRemainder,fifo);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetRemainderSegNum",rtn);
        }

        if ( 0 != crdRemainder )
        {
            printf("\nCrd Run Empty Error!\n");
        }
        else
        {
            printf("\nCrd Motion Done !\n");
        }
    }

    return 0;
}


int _tmain(int argc, _TCHAR* argv[])
{
    short rtn;                         // 指令返回值
    short core;                        // 需要执行例程的运动控制器核号
    short axis;                        // 需要初始化的轴起始索引号
    short axisCount;                   // 需要初始化的轴数量，从轴起始索引号开始算起

    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    core = 1;
    axis = 1;
    axisCount = 8;
    rtn = InitMc(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return rtn;
    }

    short posCompareIndex;             // 位置比较索引
    short axisX,axisX;                 // 位置比较的x轴 位置比较的y轴
    TPosCompareLinear linear;
    TPosCompareInfo posCompareInfo;
    posCompareIndex = 1;               // 模块上的第一路位置比较逻辑索引为1
    axisX = 1;
    axisY = 2;
	//初始化位置比较并压入2000000条数据
    rtn = InitSetPosCompareFunction(core,posCompareIndex,axisX,axisY);
    if ( 0 != rtn )
    {
        return rtn;
    }

    // 初始化插补坐标系和前瞻
    crd = 1;                           // 指定测试的插补坐标系号为1
    fifo = 0;                          // 指定测试的插补坐标系缓冲区号为0
    rtn = InitCrdAndLa(core,crd,fifo);
    if ( 0 != rtn )
    {
        return rtn;
    }

    // 压插补数据，包含pso开关指令
    endPos[0] = 0;                     // 初始化x轴插补数据段目标位置为0
    endPos[1] = 0;                     // 初始化y轴插补数据段目标位置为0
    synVel = 100;                      // 插补数据段合成目标速度，单位：mm/s
    synAcc = 50;                       // 插补数据段合成目标加速度，单位：mm/s^2
    segNum = 0;                        // 初始化插补数据段段号为0
    override2 = 0;                     // 插补运动倍率选择标志，0：选择第一个倍率，1：选择第二个倍率


    endPos[0] = 0; endPos[1] = 0; segNum = 1;
    rtn = GTN_LnXYEx(core,crd,endPos[0],endPos[1],synVel,synAcc,segNum,override2,fifo);
    endPos[0] = 2005; endPos[1] = 2005; segNum = 1;
    rtn = GTN_LnXYEx(core,crd,endPos[0],endPos[1],synVel,synAcc,segNum,override2,fifo);	
    if ( 0 != rtn )
    {
        return CommandHandler("PushCrdData",rtn);
    }

    do 
    {
        rtn = GTN_CrdDataEx(core,crd,NULL,fifo);
    } while ( 1 == rtn);

    // 启动插补运动
    rtn = GTN_CrdStart(core,1<<(crd-1),fifo<<(crd-1));
    if ( 0 != rtn )
    {
        return rtn;
    }
    short crdRun;                      // 插补运动状态
    do 
    {
        // 运动过程中读取当前状态
        rtn = GetMotionInfo(core,crd,fifo,posCompareIndex,&crdRun);
        if ( 0 != rtn )
        {
            return rtn;
        }
    } while ( 1 == crdRun );
    // 关闭位置比较功能
    rtn =  GTN_PosCompareStop(core,posCompareIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_PosCompareStop",rtn);
    }

    // 关闭控制器
    rtn = GTN_Close();
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_Close",rtn);
    }

    printf("Press Any Key To Exit !\n");
    getchar();

    return 0;
}

