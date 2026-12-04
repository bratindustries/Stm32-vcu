CC		= gcc
CPP	= g++
LD		= g++
CP		= cp
CFLAGS    = -std=c99 -ggdb -I../include -I../libopeninv/include
CPPFLAGS    = -ggdb -I../include -I../libopeninv/include
LDFLAGS     = -g
BINARY		= test_vcu
OBJS		= test_main.o my_string.o params.o throttle.o test_throttle.o Maintainer12V.o test_maintainer12v.o \
              NissanPDM.o i3LIM.o CPC.o Foccci.o test_proximitypilot.o \
              outlanderCharger.o ElconCharger.o test_acchargecontrol.o \
              m3hvcshunt.o test_m3hvcshunt.o teslahvcbms.o test_teslahvcbms.o
VPATH = ../src ../src/dcdc ../src/chargers ../src/inverters ../src/bms ../libopeninv/src

all: $(BINARY)

$(BINARY): $(OBJS)
	$(LD) $(LDFLAGS) -o $(BINARY) $(OBJS)

test_main.o: test_list.h
NissanPDM.o i3LIM.o CPC.o Foccci.o test_proximitypilot.o: ../include/chargers/ProximityPilot.h
test_acchargecontrol.o: ../include/chargers/AcChargeControl.h ../include/chargers/ProximityPilot.h
m3hvcshunt.o test_m3hvcshunt.o: ../include/m3hvcshunt.h
teslahvcbms.o test_teslahvcbms.o: ../include/bms/teslahvcbms.h
outlanderCharger.o test_acchargecontrol.o: CPPFLAGS += -DSTM32F1 -I../libopencm3/include

%.o: ../%.cpp
	$(CPP) $(CPPFLAGS) -o $@ -c $<

%.o: ../%.c
	$(CC) $(CFLAGS) -o $@ -c $<

clean:
	rm -f $(OBJS) $(BINARY)
