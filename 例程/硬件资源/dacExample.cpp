// dacExample.cpp : 定义控制台应用程序的入口点。

// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：控制器模拟量输入输出功能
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

int _tmain(int argc, _TCHAR* argv[])
{
	short core = 1;
	short rtn;
	int i;
    long status;
	short overTime;
	short index,count;
	short readValue[2];
    short writeValue[2];
    double readVoltage[2];
	//打开控制器
	rtn = GTN_OpenCard(CHANNEL_PCIE,NULL,NULL);
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_OpenCard",rtn);
	}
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
	
	//设置模拟量输出,从第1路开始连续设置2路DAC输出。
	index = 1;
	count = 2;
    for (i = 1; i <= count;i++)
    {
        // 初始化输出值
        writeValue[i-1] = 16384;//对应5V
    }
	rtn = GTN_SetDac(core,index,writeValue,count);
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_SetDac",rtn);
	}
    //读取模拟量输出
    rtn = GTN_GetDac(core,index,readValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetDac",rtn);
    }
	for (i = 1; i <= count;i++)
	{
		// 显示dac输出的数值，该数值是控制器的数值，实际输出需要测量硬件
		printf("dacIndex = %d,value = %d\n",i,readValue[i-1]);
	}
    // 设置非轴dac输出
    rtn = GTN_SetAuDac(core,index,writeValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetAuDac",rtn);
    }
    // 读取非轴dac输出
    rtn = GTN_GetAuDac(core,index,readValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetAuDac",rtn);
    }
    for (i = 1; i <= count;i++)
    {
        // 显示dac输出的数值，该数值是控制器的数值，实际输出需要测量硬件
        printf("auDacIndex = %d,value = %d\n",i,readValue[i-1]);
    }
    // 读取模拟量输入电压值
    rtn = GTN_GetAdc(core,index,readVoltage,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetAdc",rtn);
    }
    for (i = 1; i <= count;i++)
    {
        // 显示adc输入的数值
        printf("adcIndex = %d,value = %.4f\n",i,readVoltage[i-1]);
    }
    // 读取非轴模拟量输入电压值
    rtn = GTN_GetAuAdc(core,index,readVoltage,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetAdc",rtn);
    }
    for (i = 1; i <= count;i++)
    {
        // 显示adc输入的数值
        printf("auAdcIndex = %d,value = %.4f\n",i,readVoltage[i-1]);
    }
	printf("Press Any Key To Exit !\n");
    getchar();
	return 0;
}
