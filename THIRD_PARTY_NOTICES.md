# 第三方代码声明

本仓库整体采用 MIT 许可证（见 `LICENSE`），但下列第三方组件**不适用**该许可证，其版权与授权条款归各自所有者。使用本仓库代码时请一并遵守这些条款。

## InvenSense Embedded Motion Driver

- 涉及文件：`MyCode/inv_mpu.c`、`MyCode/inv_mpu.h`、`MyCode/inv_mpu_dmp_motion_driver.c`、`MyCode/inv_mpu_dmp_motion_driver.h`、`MyCode/dmpKey.h`、`MyCode/dmpmap.h`
- 版权：Copyright (C) 2011-2012 InvenSense Corporation, All Rights Reserved.
- 说明：上述文件为 InvenSense（现 TDK InvenSense）发布的传感器驱动，其中包含以二进制数组形式内嵌的 DMP 固件镜像。原始文件头部引用随驱动分发的 `License.txt`，该文件未随本仓库一并提供。
- 本仓库中包含这些文件，仅为配合本项目的学习与研究用途，**不构成对这些文件的任何再授权**。商业使用、二次分发或以其他方式利用，请自行向 TDK InvenSense 取得授权。

## STM32 HAL 驱动与 CMSIS

- 涉及目录：`Drivers/STM32F1xx_HAL_Driver/`、`Drivers/CMSIS/`
- 版权：Copyright (c) 2017 STMicroelectronics International N.V. / ARM Limited
- 许可：BSD-3-Clause，完整条款见各目录下的 `LICENSE.txt`。

## OLED / 软件 I2C / MPU6050 基础驱动

- 涉及文件：`Core/Src/oled.c`、`Core/Inc/oledfont.h`、`MyCode/IIC.c`、`MyCode/mpu6050.c`
- 说明：整理自公开教程与示例代码，原始出处无法确切追溯。若原作者对本仓库的使用方式有异议，请提交 issue，将及时调整或移除。
