// extModuleExample.cpp : 定义控制台应用程序的入口点。
//
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：控制器设置扩展模块输入输出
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
	short core = 1;                // 指令核参数
	short rtn;                     // 指令返回值
    long status;                   // 开卡返回的详细错误
	short overTime;                // 网络初始化的延时时间
	short index,count;             // 扩展模块的输入输出起始序号和个数
	long writeValue,readValue;     // 数字量扩展模块的输出值和输入值
    long mask;                     // 数字量输出的掩码
    double aoValue,aiValue;        // 模拟量扩展模块的输出和输入电压值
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
//数字量模块的输入输出操作
    // 设置数字量扩展模块输出,从第1路开始，连续32路的输出。
    index = 1;
    mask = 0xffffffff;
    writeValue = 0xaaaa5555;
    rtn= GTN_SetExtDo(core,index,writeValue,mask);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetExtDo",rtn);
    }
    // 读取数字量扩展模块输出,从第1路开始，连续32路的输出。
    rtn = GTN_GetExtDo(core,index,&readValue);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetExtDo",rtn);
    }
    printf("doIndex = %d,value=0x%lx\n" ,index,readValue);
    // 读取数字量扩展模块输入,从第1路开始，连续32路的输出。
    rtn = GTN_GetExtDi(core,index,&readValue);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetExtDi",rtn);
    }
    printf("diIndex = 1,value=0x%x\n" ,index,readValue);

// 模拟量模块的输入和输出去
    // 设置第1路模拟量扩展模块输出。
    index = 1;
    aoValue = 5;
    count = 1;
    rtn= GTN_SetExtAo(core,index,&aoValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetExtAo",rtn);
    }
    // 读取第1路模拟量扩展模块输出,读取的数据是设置的值，硬件实际输出需要另外测量。
    rtn = GTN_GetExtAo(core,index,&aoValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetExtAo",rtn);
    }
    printf("aoIndex = %d,value=%.4f\n" ,index,aoValue);
   // 读取第1路模拟量扩展模块输入，单位为伏特。
    rtn = GTN_GetExtAi(core,index,&aiValue,count);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_GetExtAi",rtn);
    }
    printf("aiIndex = %d,value=%.4f\n" ,index,aiValue);

	printf("Press Any Key To Exit !\n");
    getchar();
	return 0;
}

