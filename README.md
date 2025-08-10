# stm32-dmx-receiver

There are a lot of different DMX512 projects on github, but all of them do not
check timings of DMX512 packet. The STM32 solution does this, but, sadly STM32
does not open source code for their DMX 512 demonstration.

This project aims to recreate STM32's design of DMX512 receiver.

Overview of STM32 solution can be found in following documents:
* UM1004 DMX 512 based LED lighting [solution](http://www.emcu.it/STM32/Lighting-Control-using-DMX512-protocol-on-STM32/DOC/UM1004%20DMX%20512%20based%20LED%20lighting%20solution.pdf)
* UM0791 Demonstration FW for the DMX-512 Communication [Protocol Receiver](http://www.emcu.it/STM32/Lighting-Control-using-DMX512-protocol-on-STM32/DOC/STM-STM32-STM32F103ZE-Learning%20Centre%20MCU-User%20Manuals-STMicroelectronics.Manuals_4.pdf)

This firmware runs on an inexpensive STM32F103C8T6 board:
* Blue Pill (HW-621)

Source code initially was generated in CubeMX and does not contain the following
CubeMX parts:
* Drivers
* Middlewares 

## Build

### Import
Open the project in CubeMX and generate code. 
(You may need to upgrade to the latest version)

### Requirements
Install [stlink-tools](https://stackoverflow.com/a/63061970):

    sudo apt-get install stlink-tools

### Steps
1. Copy Drivers and Middlewares directories into the project (CubeMX does it)
2. make
3. make flash
