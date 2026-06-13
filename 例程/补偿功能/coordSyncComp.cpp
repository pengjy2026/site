
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：坐标系同步补偿示例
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

#define CRD_AXIS_X             1                 // 坐标系X轴序号
#define CRD_AXIS_Y             2                 // 坐标系Y轴序号
#define COMPEN_AXIS_X          3                 // 同步坐标系X轴序号
#define COMPEN_AXIS_Y          4                 // 同步坐标系Y轴序号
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
 * @brief 建立插补坐标系，压入数据点并启动插补运动
 * @param core 插补坐标系所在的核号
 * @param crd 插补坐标系号
 * @param fifo 插补坐标系缓存区号
 * @return 0表示成功，非0表示失败
*/
short CrdMotion(short core,short crd,short fifo)
{
    short rtn;
    TCrdPrm crdPrm;                    // 插补坐标系参数
    // 建立插补坐标系
    memset(&crdPrm,0,sizeof(crdPrm));  // 将结构体参数全部初始化为0
    crdPrm.dimension = 2;              // 二维坐标系
    crdPrm.profile[0] = CRD_AXIS_X;    // x轴，此处为规划器1为坐标系的x轴
    crdPrm.profile[1] = CRD_AXIS_Y;    // y轴，此处为规划器2为坐标系的y轴
    crdPrm.synVelMax = 500;            // 最大合成速度，单位：脉冲/ms
    crdPrm.synAccMax = 10;             // 最大合成加速度，单位：脉冲/ms^2
    crdPrm.evenTime = 0;               // 最小匀速时间，单位：ms
    crdPrm.setOriginFlag = 0;          // 坐标系原点设置标志，0：使用当前规划位置作为坐标系原点
                                       //                     1：使用crdPrm.originPos[8]中设置的位置作为坐标系原点
    rtn = GTN_SetCrdPrm(core,crd,&crdPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCrdPrm",rtn);
    }
    // 清空插补缓冲区
    rtn = GTN_CrdClear(core,crd,fifo);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdClear",rtn);
    }
    long endPos[2];                  // 插补数据段目标位置
    double synVel;                     // 插补数据段合成目标速度
    double synAcc;                     // 插补数据段合成加速度
    endPos[0] = 0;                     // 初始化x轴插补数据段目标位置为0
    endPos[1] = 0;                     // 初始化y轴插补数据段目标位置为0
    synVel = 10;                      // 插补数据段合成目标速度，单位：mm/s
    synAcc = 5;                       // 插补数据段合成目标加速度，单位：mm/s^2

    // 压直线插补数据
    endPos[0] = 10000;
    endPos[1] = 10000;
    rtn = GTN_LnXY(core,crd,endPos[0],endPos[1],synVel,synAcc,0,fifo);
    // 启动插补运动
    rtn = GTN_CrdStart(core,1<<(crd-1),fifo<<(crd-1));
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdStart",rtn);
    }
    return rtn;
}
int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    short crdRun;                      // 插补坐标系的运动状态
    long crdExecuteSegNum;             // 插补段号
    short crd;                         // 插补坐标系号
    short fifo;                        // 插补数据使用的缓冲区号
    crd = 1;                           // 指定测试的插补坐标系号为1
    fifo = 0;                          // 指定测试的插补坐标系缓冲区号为0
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
    /*rtn = GTN_AxisOn(core,CRD_AXIS_X);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }
    rtn = GTN_AxisOn(core,CRD_AXIS_Y);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    rtn = GTN_AxisOn(core,COMPEN_AXIS_X);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    }
    rtn = GTN_AxisOn(core,COMPEN_AXIS_Y);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    }
    }*/

    // 设置坐标系同步补偿的参数并使能，参考工件坐标系、同步工件坐标与原始坐标系的转换关系
    TCoordSyncCompPrm compPrm;
    short index;
    index = 1;
    rtn =GTN_GetCoordSyncCompPrm(core,index,&compPrm);
    compPrm.enable = 1;
    compPrm.refType = MC_PROFILE;
    compPrm.refIndex[0] = CRD_AXIS_X;            // x轴参考轴为规划轴1
    compPrm.refIndex[1] = CRD_AXIS_Y;            // y轴参考轴为规划轴2
    compPrm.offset[0] = 100;
    compPrm.offset[1] = 100;
    compPrm.refTrans.translateion[0] = 0;
    compPrm.refTrans.translateion[1] = 0;
    compPrm.refTrans.theta = 0;
    compPrm.syncTrans.translateion[0] = 1;
    compPrm.syncTrans.translateion[1] = 1;
    compPrm.syncTrans.theta = 10;
    rtn =GTN_SetCoordSyncCompPrm(core,index,&compPrm);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetCoordSyncCompPrm", rtn);
    }

    //设置同步坐标系的轴为补偿模式
    TPrfComp prfComp;
    prfComp.type = COMP_TYPE_COORD_SYNC;
    prfComp.index = index;
    prfComp.subIndex = 1;
    rtn =GTN_PrfComp(core,COMPEN_AXIS_X,&prfComp);           // 设置坐标系x轴对应的补偿轴
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_PrfComp", rtn);
    }
    prfComp.type = COMP_TYPE_COORD_SYNC;
    prfComp.index = index;
    prfComp.subIndex = 2;
    rtn =GTN_PrfComp(core,COMPEN_AXIS_Y,&prfComp);           // 设置坐标系Y轴对应的补偿轴
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_PrfComp", rtn);
    }
    // 使能补偿轴的补偿功能
    rtn =GTN_PrfCompEnable(core,COMPEN_AXIS_X,1);// 轴3补偿使能打开，参考轴(规划轴1)开始运动，则开始补偿
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_PrfCompEnable", rtn);
    }
    rtn =GTN_PrfCompEnable(core,COMPEN_AXIS_Y,1);// 轴4补偿使能打开，参考轴(规划轴2)开始运动，则开始补偿
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_PrfCompEnable", rtn);
    }
    // 1,2轴插补运动
    rtn = CrdMotion(core,crd,fifo);
    if ( 0 != rtn )
    {
        return rtn;
    }

    double compensatePos[2];                     // 同步坐标系的轴位置
    double originPos[2];                         // 参考坐标系的轴位置
    do 
    {
        // 读取坐标系运动状态
        rtn = GTN_CrdStatus(core,crd,&crdRun,&crdExecuteSegNum,fifo);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_CrdStatus",rtn);
        }
        // 读取参考坐标系的各轴位置
        rtn = GTN_GetCrdPos(core,crd,originPos);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCrdPos",rtn);
        }
        // 读取当前参考坐标点转换后的同步坐标系的位置
        rtn = GTN_GetCoordSyncCompValue(core, index, originPos[0], originPos[1], &compensatePos[0], &compensatePos[1]);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCoordSyncCompValue",rtn);
        }
        printf("crdRun = %d,xPos = %lf, yPos = %lf, CompeValX = %lf, compenValY = %lf\r",crdRun,originPos[0],originPos[1],compensatePos[0],compensatePos[1]);
    } while ( 1 == crdRun );

     printf("\n");

	//关闭控制器
	rtn = GTN_Close();
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_Close",rtn);
	}

	printf("Press Any Key To Exit !\n");
    getchar();

	return 0;
}

