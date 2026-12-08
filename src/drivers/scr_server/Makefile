##############################################################################
#
#    file                 : Makefile
#    created              : Tue Dec 18 23:40:54 CET 2007
#    copyright            : (C) 2002 Daniele Loiacono
#
##############################################################################

ROBOT       = scr_server
MODULE      = ${ROBOT}.so
MODULEDIR   = drivers/${ROBOT}

SOURCES     = ${ROBOT}.cpp \
              sensors.cpp \
              SimpleParser.cpp \
              CarControl.cpp \
              ObstacleSensors.cpp \
              mycar.cpp \
              pathfinder.cpp \
              trackdesc.cpp \
              spline.cpp

SHIPDIR     = drivers/${ROBOT}
SHIP        = ${ROBOT}.xml
SHIPSUBDIRS = 0 1 2 3 4 5 6 7 8 9

PKGSUBDIRS  = ${SHIPSUBDIRS}

src-robots-scr_server_PKGFILES = $(shell find * -maxdepth 0 -type f -print)
src-robots-scr_server_PKGDIR   = ${PACKAGE}-${VERSION}/$(subst ${TORCS_BASE},,$(shell pwd))

include ${MAKE_DEFAULT}

TITA_INC = -I../tita -I${TORCS_BASE}/export/include -I${TORCS_BASE}

mycar.o: ../tita/mycar.cpp ../tita/mycar.h ../tita/berniw.h
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(TITA_INC) -c ../tita/mycar.cpp -o mycar.o

pathfinder.o: ../tita/pathfinder.cpp ../tita/pathfinder.h ../tita/berniw.h
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(TITA_INC) -c ../tita/pathfinder.cpp -o pathfinder.o

trackdesc.o: ../tita/trackdesc.cpp ../tita/trackdesc.h ../tita/berniw.h
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(TITA_INC) -c ../tita/trackdesc.cpp -o trackdesc.o

spline.o: ../tita/spline.cpp ../tita/spline.h
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(TITA_INC) -c ../tita/spline.cpp -o spline.o


# tita sources live in ../tita – generate dependencies from there
TITA_SRC = mycar.cpp pathfinder.cpp trackdesc.cpp spline.cpp

.depend:
	$(CPP) $(INCFLAGS) -I../tita $(CFLAGSD) $(COMPILFLAGS) \
	  $(filter-out $(TITA_SRC),$(SOURCES)) $(addprefix ../tita/,$(TITA_SRC)) > .depend
