/***************************************************************************

    file                 : scr_server.cpp
    copyright            : (C) 2007 Daniele Loiacono

 ***************************************************************************/

/***************************************************************************
 *                                                                         *
 *   This program is free software; you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation; either version 2 of the License, or     *
 *   (at your option) any later version.                                   *
 *                                                                         *
 ***************************************************************************/

#ifdef _WIN32
#include <windows.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <iostream>
#include <sstream>
#include <ctime>

#include <tgf.h>
#include <track.h>
#include <car.h>
#include <raceman.h>
#include <robottools.h>
#include <robot.h>
#include "sensors.h"
#include "SimpleParser.h"
#include "CarControl.h"
#include "ObstacleSensors.h"

// Tita racing-line planner
#include "../tita/berniw.h"

#ifdef _WIN32
typedef sockaddr_in tSockAddrIn;
typedef int socklen_t;
#define CLOSE(x) closesocket(x)
#define INVALID(x) x == INVALID_SOCKET
#else
typedef int SOCKET;
typedef struct sockaddr_in tSockAddrIn;
#define CLOSE(x) close(x)
#define INVALID(x) x < 0
#endif

#ifndef _WIN32
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <unistd.h>
#endif

/*** defines for UDP *****/
#define UDP_LISTEN_PORT 3001
#define UDP_ID "SCR"
#define UDP_DEFAULT_TIMEOUT 10000
#define UDP_MSGLEN 4096
//#define __UDP_SERVER_VERBOSE__
/************************/

static int UDP_TIMEOUT = UDP_DEFAULT_TIMEOUT;

#define NBBOTS 10

#define RACE_RESTART 1
//#define __STEP_LIMIT__ 10000
//#define __DISABLE_RESTART__
//#define __PRINT_RACE_RESULTS__

double __SENSORS_RANGE__;
#define __FOCUS_RANGE__ 200

/*** Noise definitions ***/
#define __NOISE_STD__ 0.1
#define __OPP_NOISE_STD__ 0.02
#define __FOCUS_NOISE_STD__ 0.01

#ifdef __PRINT_RACE_RESULTS__
static tdble bestLap[NBBOTS];
static tdble damages[NBBOTS];
static tdble totalTime[NBBOTS];
static int position[NBBOTS];
static int curPosition=0;
static int bonusBest;
static int bonusDamage;
static char *trackName;
#endif

static tTrack	*curTrack;
static int RESTARTING[NBBOTS];

// Tita planner state. TrackDesc is shared for the current TORCS track.
// MyCar and OtherCar are per SCR bot (because each bot has its own car pointer/state (i think)).
static TrackDesc* titaTrackDesc = NULL;
static MyCar* titaMyCar[NBBOTS] = { NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL };
static OtherCar* titaOtherCars[NBBOTS] = { NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL };
static double titaCurrentTime[NBBOTS] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

static void initTrack(int index, tTrack* track, void *carHandle, void **carParmHandle, tSituation *s);
static void newrace(int index, tCarElt* car, tSituation *s);
static void drive(int index, tCarElt* car, tSituation *s);
static void endrace(int index, tCarElt *car, tSituation *s);
static void shutdown(int index);
static int  InitFuncPt(int index, void *pt);

static double normRand(double avg,double std);
static double segmentCurvature(const tTrackSeg* seg);
static double lookaheadCurvature(const tCarElt* car, double lookaheadDist);
static bool sampleTitaPathPoint(MyCar* myc, Pathfinder* mpf, double lookaheadDist, double* x, double* y);
static double lookaheadTitaCurvatureSplineLike(MyCar* myc, Pathfinder* mpf, double lookaheadDist);
static void cleanupTitaBot(int index);
static void cleanupTitaAll(void);

// Lateral position of a global point in SCR trackPos units: 2 * toMiddle / width of the
// asphalt, +1 on the left edge, -1 on the right edge. Tita's own TrackDesc cannot be used
// for this: it widens corners with an inside kerb by 1.5 m, which shifts its middle and width.
static float scrTrackPos(tCarElt* car, const vec2d* loc)
{
    tTrkLocPos p;
    RtTrackGlobal2Local(car->_trkPos.seg, loc->x, loc->y, &p, TR_LPOS_MAIN);
    return float(2.0 * p.toMiddle / p.seg->width);
}

/**** variables for UDP ***/
static int listenSocket[NBBOTS];
socklen_t clientAddressLength[NBBOTS];
tSockAddrIn clientAddress[NBBOTS], serverAddress[NBBOTS];
/************************************************/

static tdble oldAccel[NBBOTS];
static tdble oldBrake[NBBOTS];
static tdble oldSteer[NBBOTS];
static tdble oldClutch[NBBOTS];
static tdble prevDist[NBBOTS];
static tdble distRaced[NBBOTS];

static int oldFocus[NBBOTS];//ML
static int oldGear[NBBOTS];

static Sensors *trackSens[NBBOTS];
static ObstacleSensors *oppSens[NBBOTS];
static Sensors *focusSens[NBBOTS];//ML
static float trackSensAngle[NBBOTS][19];

static const char* botname[NBBOTS] = {"scr_server 1", "scr_server 2", "scr_server 3", "scr_server 4", "scr_server 5", "scr_server 6", "scr_server 7", "scr_server 8", "scr_server 9", "scr_server 10"};

static unsigned long total_tics[NBBOTS];

/*
 * Module entry point
 */
extern "C" int
    scr_server(tModInfo *modInfo)
{
    memset(modInfo, 0, 10*sizeof(tModInfo));

	for (int i = 0; i < NBBOTS; i++) {
		modInfo[i].name    = strdup(botname[i]);  // name of the module (short).
		modInfo[i].desc    = strdup(botname[i]);  // Description of the module (can be long).
		modInfo[i].fctInit = InitFuncPt;// Init function.
		modInfo[i].gfId    = ROB_IDENT;	// Supported framework version.
		modInfo[i].index   = i;		// Indices from 0 to 9.
	}
    return 0;
}

/* Module interface initialization. */
static int
InitFuncPt(int index, void *pt)
{
    tRobotItf *itf  = (tRobotItf *)pt;

    itf->rbNewTrack = initTrack; /* Give the robot the track view called */
    /* for every track change or new race */
    itf->rbNewRace  = newrace; 	 /* Start a new race */
    itf->rbDrive    = drive;	 /* Drive during race */
    itf->rbPitCmd   = NULL;
    itf->rbEndRace  = endrace;	 /* End of the current race */
    itf->rbShutdown = shutdown;	 /* Called before the module is unloaded */
    itf->index      = index; 	 /* Index used if multiple interfaces */

	#ifdef _WIN32
     /* WinSock Startup */

     WSADATA wsaData={0};
     WORD wVer = MAKEWORD(2,2);
     int nRet = WSAStartup(wVer,&wsaData);

     if(nRet == SOCKET_ERROR)
     {
 	std::cout << "Failed to init WinSock library" << std::endl;
	exit(1);
     }
#endif

    return 0;
}

/* Called for every track change or new race. */
static void
initTrack(int index, tTrack* track, void *carHandle, void **carParmHandle, tSituation *s)
{
    curTrack = track;
    *carParmHandle = NULL;

    // Build Titas 1 m resolution track description once per track.
    // If TORCS switches track, all old Tita state must go away because
    // Pathfinder keeps path buffers that belong to the old TrackDesc.
    if ((titaTrackDesc != NULL) && (titaTrackDesc->getTorcsTrack() != track)) {
        cleanupTitaAll();
    }
    if (titaTrackDesc == NULL) {
        titaTrackDesc = new TrackDesc(track);
    }

#ifdef _PRINT_RACE_RESULTS__
    trackName = strrchr(track->filename, '/') + 1;
#endif
}

/* Start a new race. */
static void
newrace(int index, tCarElt* car, tSituation *s)
{

    total_tics[index]=0;

    /***********************************************************************************
    ************************* UDP client identification ********************************
    ***********************************************************************************/

    bool identified=false;
    char line[UDP_MSGLEN];

    // Set timeout
    if (getTimeout()>0)
    	UDP_TIMEOUT = getTimeout();

    //Set sensor range
    if (strcmp(getVersion(),"2009")==0)
    {
    	__SENSORS_RANGE__ = 100;
    	printf("*****2009*****\n");
    }
    else if (strcmp(getVersion(),"2010")==0 || strcmp(getVersion(),"2011")==0 || strcmp(getVersion(),"2012")==0 || strcmp(getVersion(),"2013")==0)
        __SENSORS_RANGE__ = 200;
    else
    {
    	printf("%s is not a recognized version",getVersion());
    	exit(0);
    }

    listenSocket[index] = socket(AF_INET, SOCK_DGRAM, 0);
    if (listenSocket[index] < 0)
    {
        std::cerr << "Error: cannot create listenSocket!";
        exit(1);
    }

    srand(time(NULL));

    // Bind listen socket to listen port.
    serverAddress[index].sin_family = AF_INET;
    serverAddress[index].sin_addr.s_addr = htonl(INADDR_ANY);
    serverAddress[index].sin_port = htons(UDP_LISTEN_PORT+index);

    if (bind(listenSocket[index],
             (struct sockaddr *) &serverAddress[index],
             sizeof(serverAddress[index])) < 0)
    {
        std::cerr << "cannot bind socket";
        exit(1);
    }

    // Wait for connections from clients.
    listen(listenSocket[index], 5);

    std::cout << "Waiting for request on port " << UDP_LISTEN_PORT+index << "\n";

    // Loop until a client identifies correctly
    while (!identified)
    {
        //std::cout << "!identified" << "\n";

        clientAddressLength[index] = sizeof(clientAddress[index]);

        // Set line to all zeroes
        memset(line, 0x0, UDP_MSGLEN);
        if (recvfrom(listenSocket[index], line, UDP_MSGLEN, 0,
                     (struct sockaddr *) &clientAddress[index],
                     &clientAddressLength[index]) < 0)
        {
            std::cerr << "Error: problem in receiving from the listen socket";
            exit(1);
        }

#ifdef __UDP_SERVER_VERBOSE__
        // show the client's IP address
        std::cout << "  from " << inet_ntoa(clientAddress[index].sin_addr);

        // show the client's port number.
        std::cout << ":" << ntohs(clientAddress[index].sin_port) << "\n";

        // Show the line
        std::cout << "  Received: " << line << "\n";
#endif

        // compare received string with the ID
        if (strncmp(line,UDP_ID,3)==0)
        {
#ifdef __UDP_SERVER_VERBOSE__
            std::cout << "IDENTIFIED" << std::endl;
#endif
            std::string initStr(line);
            if (SimpleParser::parse(initStr,std::string("init"),trackSensAngle[index],19)==false)
            {
            	for (int i = 0; i < 19; ++i) {
            		trackSensAngle[index][i] = -90 + 10.0*i;
                    std::cout << "trackSensAngle[" << i << "] " << trackSensAngle[index][i] << std::endl;
				}
            }
            char line[UDP_MSGLEN];
            sprintf(line,"***identified***");
            // Sending the car state to the client
            if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
                       (struct sockaddr *) &clientAddress[index],
                       sizeof(clientAddress[index])) < 0)
                std::cerr << "Error: cannot send identification message";
            identified=true;
        }
    }

	focusSens[index] = new Sensors(car, 5);//ML
	for (int i = 0; i < 5; ++i) {//ML
		focusSens[index]->setSensor(i,(car->_focusCmd)+i-2.0,200);//ML
	}//ML

    // Initialization of track sensors
    trackSens[index] = new Sensors(car, 19);
    for (int i = 0; i < 19; ++i) {
    	trackSens[index]->setSensor(i,trackSensAngle[index][i],__SENSORS_RANGE__);
#ifdef __UDP_SERVER_VERBOSE__
    	std::cout << "Set Track Sensors " << i+1 << " at angle " << trackSensAngle[index][i] << std::endl;
#endif
	}
    // Initialization of opponents sensors
    oppSens[index] = new ObstacleSensors(36, curTrack, car, s, (int) __SENSORS_RANGE__);

    // Initialize Tita planner for this SCR bot.
    // MyCar constructs a Pathfinder and precomputes the static optimal path.
    cleanupTitaBot(index);
    if (titaTrackDesc == NULL) {
        titaTrackDesc = new TrackDesc(curTrack);
    }
    titaOtherCars[index] = new OtherCar[s->_ncars];
    for (int i = 0; i < s->_ncars; i++) {
        titaOtherCars[index][i].init(titaTrackDesc, s->cars[i], s);
    }
    titaMyCar[index] = new MyCar(titaTrackDesc, car, s);
    titaCurrentTime[index] = s->currentTime;

    prevDist[index]=-1;
}

/* Drive during race. */
static void
drive(int index, tCarElt* car, tSituation *s)
{

    total_tics[index]++;

#ifdef __PRINT_RACE_RESULTS__
    bestLap[index]=car->_bestLapTime;
    damages[index]=car->_dammage;
    totalTime[index]=car->_timeBehindLeader;
#endif

#ifdef __DISABLE_RESTART__
    if (RESTARTING[index]==1)
    {

	char line[101];
        clientAddressLength[index] = sizeof(clientAddress[index]);

        // Set line to all zeroes
        memset(line, 0x0, 101);
        if (recvfrom(listenSocket[index], line, 100, 0,
                     (struct sockaddr *) &clientAddress[index],
                     &clientAddressLength[index]) < 0)
        {
            std::cerr << "Error: problem in receiving from the listen socket";
            exit(1);
        }

#ifdef __UDP_SERVER_VERBOSE__
        // show the client's IP address
        std::cout << "  from " << inet_ntoa(clientAddress[index].sin_addr);

        // show the client's port number.
        std::cout << ":" << ntohs(clientAddress[index].sin_port) << "\n";

        // Show the line
        std::cout << "  Received: " << line << "\n";
#endif

        // compare received string with the ID
        if (strncmp(line,UDP_ID,3)==0)
        {
#ifdef __UDP_SERVER_VERBOSE__
            std::cout << "IDENTIFIED" << std::endl;
#endif
            char line[UDP_MSGLEN];
            sprintf(line,"***identified***");
            // Sending the car state to the client
            if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
                       (struct sockaddr *) &clientAddress[index],
                       sizeof(clientAddress[index])) < 0)
                std::cerr << "Error: cannot send identification message";
		RESTARTING[index]=0;
        }
    }
#endif

    // local variables for UDP
    struct timeval timeVal;
    fd_set readSet;

    // computing distance to middle
    float dist_to_middle = 2*car->_trkPos.toMiddle/(car->_trkPos.seg->width);
    // computing the car angle wrt the track axis
    float angle =  RtTrackSideTgAngleL(&(car->_trkPos)) - car->_yaw;
    NORM_PI_PI(angle); // normalize the angle between -PI and + PI

	//Update focus sensors' angle
	for (int i = 0; i < 5; ++i) {
		focusSens[index]->setSensor(i,(car->_focusCmd)+i-2.0,200);
	}

    // update the value of track sensors only as long as the car is inside the track
    float trackSensorOut[19];
	float focusSensorOut[5];//ML
    if (dist_to_middle<=1.0 && dist_to_middle >=-1.0 )
    {
        trackSens[index]->sensors_update();
		for (int i = 0; i < 19; ++i)
        {
            trackSensorOut[i] = trackSens[index]->getSensorOut(i);
            if (getNoisy())
            	trackSensorOut[i] *= normRand(1,__NOISE_STD__);
        }
		focusSens[index]->sensors_update();//ML
		if ((car->_focusCD <= car->_curLapTime + car->_curTime)//ML Only send focus sensor reading if cooldown is over
			&& (car->_focusCmd != 360))//ML Only send focus reading if requested by client
		{//ML
			for (int i = 0; i < 5; ++i)
			{
				focusSensorOut[i] = focusSens[index]->getSensorOut(i);
				if (getNoisy())
					focusSensorOut[i] *= normRand(1,__FOCUS_NOISE_STD__);
			}
			car->_focusCD = car->_curLapTime + car->_curTime + 1.0;//ML Add cooldown [seconds]
		}//ML
		else//ML
		{//ML
			for (int i = 0; i < 5; ++i)//ML
			    focusSensorOut[i] = -1;//ML During cooldown send invalid focus reading
		}//ML
    }
    else
    {
        for (int i = 0; i < 19; ++i)
        {
            trackSensorOut[i] = -1;
        }
		for (int i = 0; i < 5; ++i)
		{
			focusSensorOut[i] = -1;
		}
    }

    // update the value of opponent sensors
    float oppSensorOut[36];
    oppSens[index]->sensors_update(s);
    for (int i = 0; i < 36; ++i)
    {
        oppSensorOut[i] = oppSens[index]->getObstacleSensorOut(i);
        if (getNoisy())
        	oppSensorOut[i] *= normRand(1,__OPP_NOISE_STD__);
    }

    float wheelSpinVel[4];
    for (int i=0; i<4; ++i)
    {
        wheelSpinVel[i] = car->_wheelSpinVel(i);
    }

    if (prevDist[index]<0)
    {
	prevDist[index] = car->race.distFromStartLine;
    }
    float curDistRaced = car->race.distFromStartLine - prevDist[index];
    prevDist[index] = car->race.distFromStartLine;
    if (curDistRaced>100)
    {
	curDistRaced -= curTrack->length;
    }
    if (curDistRaced<-100)
    {
	curDistRaced += curTrack->length;
    }

    distRaced[index] += curDistRaced;

    // Look ahead curvature variables.
    float curv0 = 0.0f;
    float curv25 = 0.0f;
    float curv50 = 0.0f;
    float curv75 = 0.0f;
    float curv100 = 0.0f;
    float curv125 = 0.0f;
    float curv150 = 0.0f;
    float curv175 = 0.0f;
    float curv200 = 0.0f;
    float curv225 = 0.0f;
    float curv250 = 0.0f;
    float curv275 = 0.0f;

    // Tita racing-line observations.
    // Positions are in SCR trackPos units (see scrTrackPos): +1 left edge, -1 right edge.
    float titaLineTrackPos = 0.0f;       // Tita path at current path segment.
    float titaTargetTrackPos = 0.0f;     // Tita steering target ahead.
    float titaLineError = 0.0f;          // current SCR trackPos - titaLineTrackPos.
    float titaTargetAngle = 0.0f;        // angle from car yaw to Tita target point [rad].
    float titaPathCurvature = 0.0f;      // curvature of Tita dynamic path at current segment [1/m].
    float titaTargetSpeed = 0.0f;        // Tita max path speed at current segment [km/h].
    float titaSteer = 0.0f;              // Tita teacher steer: +left, -right.
    float titaGas = 0.0f;                // Tita teacher accel/gas command [0, 1].
    float titaBrake = 0.0f;              // Tita teacher brake command [0, 1].
    float titaValid = 0.0f;

    if (titaTrackDesc != NULL && titaMyCar[index] != NULL && titaOtherCars[index] != NULL) {
        MyCar* myc = titaMyCar[index];
        Pathfinder* mpf = myc->getPathfinderPtr();

        myc->update(titaTrackDesc, car, s);

        if (titaCurrentTime[index] != s->currentTime) {
            titaCurrentTime[index] = s->currentTime;
            for (int i = 0; i < s->_ncars; i++) {
                titaOtherCars[index][i].update();
            }
        }

        // This is the same call Tita uses before steering. With one car, this is
        // basically the optimized racing line; with opponents, it may become the
        // dynamic avoidance/overtake path.
        mpf->plan(myc->getCurrentSegId(), car, s, myc, titaOtherCars[index]);

        // Assetto Corsa Gym-style look-ahead curvature:
        // point-sampled curvature on the Tita/reference path.
        curv0 = float(lookaheadTitaCurvatureSplineLike(myc, mpf,  0.0));
        curv25 = float(lookaheadTitaCurvatureSplineLike(myc, mpf,  25.0));
        curv50 = float(lookaheadTitaCurvatureSplineLike(myc, mpf,  50.0));
        curv75 = float(lookaheadTitaCurvatureSplineLike(myc, mpf,  75.0));
        curv100 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 100.0));
        curv125 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 125.0));
        curv150 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 150.0));
        curv175 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 175.0));
        curv200 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 200.0));
        curv225 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 225.0));
        curv250 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 250.0));
        curv275 = float(lookaheadTitaCurvatureSplineLike(myc, mpf, 275.0));

        int curId = myc->currentpathsegid;
        int targetId = myc->destpathsegid;

        vec2d* lineLoc = myc->dynpath->getLoc(curId);
        vec2d* targetLoc = myc->dynpath->getLoc(targetId);

        double lineWidth = titaTrackDesc->getSegmentPtr(curId)->getWidth();
        double targetWidth = titaTrackDesc->getSegmentPtr(targetId)->getWidth();

        if (lineWidth > 0.0 && targetWidth > 0.0) {
            titaLineTrackPos = scrTrackPos(car, lineLoc);
            titaTargetTrackPos = scrTrackPos(car, targetLoc);
            titaLineError = dist_to_middle - titaLineTrackPos;

            titaTargetAngle = float(atan2(targetLoc->y - car->_pos_Y, targetLoc->x - car->_pos_X) - car->_yaw);
            NORM_PI_PI(titaTargetAngle);

            double r = myc->dynpath->getRadius(curId);
            if (fabs(r) > 1e-9 && fabs(r) < RMAX) {
                titaPathCurvature = float(1.0 / r);
            }

            double speedsqr = myc->dynpath->getSpeedsqr(curId);
            if (speedsqr > 0.0) {
                titaTargetSpeed = float(sqrt(speedsqr) * 3.6);
            }

            // ------------------------------------------------------------
            // Tita teacher action: steer, gas, brake.
            // This mirrors the normal Tita drive() logic but does NOT write
            // to car->_steerCmd / car->_accelCmd / car->_brakeCmd.
            // Tita/SCR steering convention: +1 = left, -1 = right.
            // ------------------------------------------------------------
            tdble b1 = 0.0;
            tdble b2 = 0.0;
            tdble b3 = 0.0;
            tdble b4 = 0.0;
            tdble b5 = 0.0;
            tdble brake = 0.0;
            tdble shiftaccel = 0.0;

            // Steering: target point + proportional path-error correction + yaw-rate damping.
            tdble teacherSteer = titaTargetAngle / car->_steerLock;

            if (!mpf->getPitStop()) {
                teacherSteer += MIN(myc->STEER_P_CONTROLLER_MAX,
                                    myc->derror * myc->STEER_P_CONTROLLER_GAIN) * myc->getErrorSgn();
                if (fabs(teacherSteer) > 1.0) {
                    teacherSteer /= fabs(teacherSteer);
                }
            } else if (car->_pit != NULL) {
                tdble dl, dw;
                RtDistToPit(car, titaTrackDesc->getTorcsTrack(), &dl, &dw);
                if (dl < 1.0f) {
                    b5 = 1.0f;
                }
            }

            double radiusNow = myc->dynpath->getRadius(myc->currentpathsegid);
            if (fabs(radiusNow) > 1e-9) {
                double omega = myc->getSpeed() / radiusNow;
                teacherSteer += myc->STEER_D_CONTROLLER_GAIN * (omega - myc->getCarPtr()->_yaw_rate);
            }

            if (teacherSteer > 1.0) teacherSteer = 1.0;
            if (teacherSteer < -1.0) teacherSteer = -1.0;
            titaSteer = float(teacherSteer);

            // Braking: same lookahead braking logic as Tita.
            if (myc->currentseg->getKfriction() > 1e-9 && myc->CFRICTION > 1e-9) {
                tdble brakecoeff = 1.0 / (2.0 * g * myc->currentseg->getKfriction() * myc->CFRICTION);
                tdble brakespeed, brakedist;
                tdble lookahead = 0.0;
                int bi = myc->getCurrentSegId();

                while (lookahead < brakecoeff * myc->getSpeedSqr()) {
                    lookahead += myc->dynpath->getLength(bi);
                    brakespeed = myc->getSpeedSqr() - myc->dynpath->getSpeedsqr(bi);
                    if (brakespeed > 0.0) {
                        tdble gm = titaTrackDesc->getSegmentPtr(myc->getCurrentSegId())->getKfriction()
                                   * myc->CFRICTION
                                   * titaTrackDesc->getSegmentPtr(myc->getCurrentSegId())->getKalpha();
                        tdble qs = myc->dynpath->getSpeedsqr(bi);
                        brakedist = brakespeed * (myc->mass / (2.0 * gm * g * myc->mass + qs * (gm * myc->ca + myc->cw)));

                        if (brakedist > lookahead - myc->getWheelTrack()) {
                            tdble qb = brakespeed * brakecoeff / brakedist;
                            if (qb > b2) {
                                b2 = qb;
                            }
                        }
                    }
                    bi = (bi + 1 + mpf->getnPathSeg()) % mpf->getnPathSeg();
                }
            }

            if (myc->getSpeedSqr() > myc->dynpath->getSpeedsqr(myc->currentpathsegid) && myc->getSpeedSqr() > 1e-9) {
                b1 = (myc->getSpeedSqr() - myc->dynpath->getSpeedsqr(myc->currentpathsegid)) / myc->getSpeedSqr();
            }

            // Avoid flying.
            if (myc->getDeltaPitch() > myc->MAXALLOWEDPITCH && myc->getSpeed() > myc->FLYSPEED) {
                b4 = 1.0;
            }

            // Brake if the car points away from the dynamic path.
            if (myc->getSpeed() > myc->TURNSPEED && myc->tr_mode == 0) {
                if (myc->derror > myc->PATHERR) {
                    vec2d *cd = myc->getDir();
                    vec2d *pd = myc->dynpath->getDir(myc->currentpathsegid);
                    float zcross = cd->x * pd->y - cd->y * pd->x;
                    if (zcross * myc->getErrorSgn() >= 0.0) {
                        double toborder = MAX(1.0, myc->currentseg->getWidth() / 2.0
                            - fabs(titaTrackDesc->distToMiddle(myc->getCurrentSegId(), myc->getCurrentPos())));
                        b3 = (myc->getSpeed() / myc->STABLESPEED) * (myc->derror - myc->PATHERR) / toborder;
                    }
                }
            }

            // Anti-lock braking, copied from Tita with small zero-speed guards.
            brake = (b1 > b2) ? b1 : b2;
            if (brake < b3) brake = b3;

            if (myc->getSpeed() > 1e-3) {
                if (brake < b4) {
                    brake = MIN(1.0, b4);
                    tdble abs_mean = (car->_wheelSpinVel(REAR_LFT) + car->_wheelSpinVel(REAR_RGT))
                                     * car->_wheelRadius(REAR_LFT) / myc->getSpeed();
                    abs_mean /= 2.0;
                    brake = brake * abs_mean;
                } else {
                    brake = MIN(1.0, brake);
                    tdble abs_min = 1.0;
                    for (int wi = 0; wi < 4; wi++) {
                        tdble slip = car->_wheelSpinVel(wi) * car->_wheelRadius(wi) / myc->getSpeed();
                        if (slip < abs_min) abs_min = slip;
                    }
                    brake = brake * abs_min;
                }
            } else {
                brake = MIN(1.0, brake);
            }

            // Reduce brake value to the approximate normal force available on the wheels.
            float weight = myc->mass * g;
            float maxForce = weight + myc->ca * myc->MAX_SPEED * myc->MAX_SPEED;
            float force = weight + myc->ca * myc->getSpeedSqr();
            if (maxForce > 1e-9) {
                brake = brake * MIN(1.0, force / maxForce);
            }
            if (b5 > 0.0f) {
                brake = b5;
            }

            // Acceleration/brake execution logic from Tita, kept local as teacher action.
            tdble cerror, cerrorh;
            cerrorh = sqrt(car->_speed_x * car->_speed_x + car->_speed_y * car->_speed_y);
            if (cerrorh > myc->TURNSPEED) {
                cerror = fabs(car->_speed_x) / cerrorh;
                if (cerror < 1e-3) cerror = 1e-3;
            } else {
                cerror = 1.0;
            }

            if (myc->tr_mode == 0) {
                if (brake > 0.0) {
                    myc->accel = 0.0;
                    titaGas = 0.0f;
                    titaBrake = float(brake * cerror);
                } else {
                    if (myc->getSpeedSqr() < myc->dynpath->getSpeedsqr(myc->getCurrentSegId())) {
                        if (myc->accel < myc->ACCELLIMIT) {
                            myc->accel += myc->ACCELINC;
                        }
                        titaGas = float(myc->accel / cerror);
                    } else {
                        if (myc->accel > 0.0) {
                            myc->accel -= myc->ACCELINC;
                        }
                        myc->accel = MIN(myc->accel / cerror, shiftaccel / cerror);
                        titaGas = float(myc->accel);
                    }

                    tdble slipspeed = myc->querySlipSpeed(car);
                    if (slipspeed > myc->TCL_SLIP) {
                        titaGas -= float(MIN((tdble)titaGas, (slipspeed - myc->TCL_SLIP) / myc->TCL_RANGE));
                    }
                    titaBrake = 0.0f;
                }
            }

            if (titaGas < 0.0f) titaGas = 0.0f;
            if (titaGas > 1.0f) titaGas = 1.0f;
            if (titaBrake < 0.0f) titaBrake = 0.0f;
            if (titaBrake > 1.0f) titaBrake = 1.0f;

            titaValid = 1.0f;
        }
    }

    /**********************************************************************
     ****************** Building state string *****************************
     **********************************************************************/

    // This is the observation in gym env.
    string stateString;

    stateString =  SimpleParser::stringify("angle", angle);
    stateString += SimpleParser::stringify("curLapTime", float(car->_curLapTime));
    if (getDamageLimit())
	    stateString += SimpleParser::stringify("damage", car->_dammage);
    else
	    stateString += SimpleParser::stringify("damage", car->_fakeDammage);
    stateString += SimpleParser::stringify("distFromStart", car->race.distFromStartLine);
    stateString += SimpleParser::stringify("distRaced", distRaced[index]);

    stateString += SimpleParser::stringify("curv0",  curv0);
    stateString += SimpleParser::stringify("curv25",  curv25);
    stateString += SimpleParser::stringify("curv50",  curv50);
    stateString += SimpleParser::stringify("curv75",  curv75);
    stateString += SimpleParser::stringify("curv100", curv100);
    stateString += SimpleParser::stringify("curv125", curv125);
    stateString += SimpleParser::stringify("curv150", curv150);
    stateString += SimpleParser::stringify("curv175", curv175);
    stateString += SimpleParser::stringify("curv200", curv200);
    stateString += SimpleParser::stringify("curv225", curv225);
    stateString += SimpleParser::stringify("curv250", curv250);
    stateString += SimpleParser::stringify("curv275", curv275);
    
    stateString += SimpleParser::stringify("titaLineTrackPos", titaLineTrackPos);
    stateString += SimpleParser::stringify("titaSteer", titaSteer);
    stateString += SimpleParser::stringify("titaGas", titaGas);
    stateString += SimpleParser::stringify("titaBrake", titaBrake);
    stateString += SimpleParser::stringify("titaValid", titaValid);
    stateString += SimpleParser::stringify("fuel", car->_fuel);
    stateString += SimpleParser::stringify("gear", car->_gear);
    stateString += SimpleParser::stringify("lastLapTime", float(car->_lastLapTime));
    stateString += SimpleParser::stringify("opponents", oppSensorOut, 36);
    stateString += SimpleParser::stringify("racePos", car->race.pos);
    stateString += SimpleParser::stringify("rpm", car->_enginerpm*10);
    stateString += SimpleParser::stringify("speedX", float(car->_speed_x  * 3.6));
    stateString += SimpleParser::stringify("speedY", float(car->_speed_y  * 3.6));
    stateString += SimpleParser::stringify("speedZ", float(car->_speed_z  * 3.6));
    stateString += SimpleParser::stringify("track", trackSensorOut, 19);
    stateString += SimpleParser::stringify("trackPos", dist_to_middle);
    stateString += SimpleParser::stringify("wheelSpinVel", wheelSpinVel, 4);
    stateString += SimpleParser::stringify("z", car->_pos_Z  - RtTrackHeightL(&(car->_trkPos)));
	stateString += SimpleParser::stringify("focus", focusSensorOut, 5);//ML
    stateString += SimpleParser::stringify("x", car->_pos_X);
    stateString += SimpleParser::stringify("y", car->_pos_Y);
    stateString += SimpleParser::stringify("roll", car->_roll);
    stateString += SimpleParser::stringify("pitch", car->_pitch);
    stateString += SimpleParser::stringify("yaw", car->_yaw);
    stateString += SimpleParser::stringify("speedGlobalX", car->_speed_X);
    stateString += SimpleParser::stringify("speedGlobalY", car->_speed_Y);
    stateString += SimpleParser::stringify("accelX", float(car->_accel_x));
    stateString += SimpleParser::stringify("accelY", float(car->_accel_y));
    stateString += SimpleParser::stringify("accelZ", float(car->_accel_z));

    char line[UDP_MSGLEN];
    sprintf(line,"%s",stateString.c_str());

if (RESTARTING[index]==0)
{
#ifdef __UDP_SERVER_VERBOSE__

    std::cout << "Sending: " << line << std::endl;
#endif

#ifdef __STEP_LIMIT__
    
    if (total_tics[index]>__STEP_LIMIT__)
    {
	RESTARTING[index] = 1;
	car->RESTART=1;

	char fileName[200];
	sprintf(fileName,"%s.txt",trackName);
	printf("%s.txt\n",trackName);
	FILE *f = fopen (fileName,"a");

	printf("Dist_raced %lf\n",distRaced[index]);
	fprintf(f,"Dist_raced %lf\n",distRaced[index]);

	fclose(f);
	return;
    }
#endif
	

    // Sending the car state to the client
    if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
               (struct sockaddr *) &clientAddress[index],
               sizeof(clientAddress[index])) < 0)
        std::cerr << "Error: cannot send car state";


    // Set timeout for client answer
    FD_ZERO(&readSet);
    FD_SET(listenSocket[index], &readSet);
    timeVal.tv_sec = 0;
    timeVal.tv_usec = UDP_TIMEOUT;
    memset(line, 0x0,UDP_MSGLEN );

    if (select(listenSocket[index]+1, &readSet, NULL, NULL, &timeVal))
    {
        // Read the client controller action
        memset(line, 0x0,UDP_MSGLEN );  // Zero out the buffer.
        int numRead = recv(listenSocket[index], line, UDP_MSGLEN, 0);
        if (numRead < 0)
        {
            std::cerr << "Error, cannot get any response from the client!";
			CLOSE(listenSocket[index]);
            exit(1);
        }

#ifdef __UDP_SERVER_VERBOSE__
        std::cout << "Received: " << line << std::endl;
#endif

        std::string lineStr(line);
        CarControl carCtrl(lineStr);
        if (carCtrl.getMeta()==RACE_RESTART)
        {
         	RESTARTING[index] = 1;
#ifdef __DISABLE_RESTART__
	        char line[UDP_MSGLEN];
        	sprintf(line,"***restart***");
        	// Sending the car state to the client
        	if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
                	   (struct sockaddr *) &clientAddress[index],
                   	sizeof(clientAddress[index])) < 0)
            	std::cerr << "Error: cannot send restart message";
#else
        car->RESTART=1;
#endif
        }

        // Set controls command and store them in variables
        oldAccel[index] = car->_accelCmd = carCtrl.getAccel();
        oldBrake[index] = car->_brakeCmd = carCtrl.getBrake();
        oldGear[index]  = car->_gearCmd  = carCtrl.getGear();
        oldSteer[index] = car->_steerCmd = carCtrl.getSteer();
        oldClutch[index] = car->_clutchCmd = carCtrl.getClutch();

		oldFocus[index] = car->_focusCmd = carCtrl.getFocus();//ML
    }
    else
    {
//#ifdef __UDP_SERVER_VERBOSE__
        std::cout << "Timeout for client answer\n";
//#endif

        // If no new controls are availables uses old ones...
        car->_accelCmd = oldAccel[index];
        car->_brakeCmd = oldBrake[index];
        car->_gearCmd  = oldGear[index];
        car->_steerCmd = oldSteer[index];
        car->_clutchCmd = oldClutch[index];

		car->_focusCmd = oldFocus[index];//ML
    }
}
else
{
        car->_accelCmd = oldAccel[index];
        car->_brakeCmd = oldBrake[index];
        car->_gearCmd  = oldGear[index];
        car->_steerCmd = oldSteer[index];
        car->_clutchCmd = oldClutch[index];

		car->_focusCmd = oldFocus[index];//ML
}
}

/* End of the current race */
static void
endrace(int index, tCarElt *car, tSituation *s)
{
    RESTARTING[index]=0;
    if (trackSens != NULL)
    {
        delete trackSens[index];
        trackSens[index] = NULL;
    }

    if (oppSens[index] != NULL)
    {
        delete oppSens[index];
        oppSens[index] = NULL;
    }
	if (focusSens[index] != NULL)//ML
    {
        delete focusSens[index];
        focusSens[index] = NULL;
    }
    cleanupTitaBot(index);
}

/* Called before the module is unloaded */
static void
shutdown(int index)
{

#ifdef __PRINT_RACE_RESULTS__
#define  max_pos 8
int points[]={10,8,6,5,4,3,2,1};
curPosition++;
position[index]=curPosition;
if (curPosition==1)
{
	bonusBest=index;
	bonusDamage=index;
}
else
{
	if (bestLap[index] < bestLap[bonusBest] && bestLap[index] > 0)
		bonusBest=index;
	if (damages[index] < damages[bonusDamage])
		bonusDamage=index;
}
if (curPosition==max_pos)
{
	char fileName[200];
	sprintf(fileName,"%s.txt",trackName);
	printf("%s.txt\n",trackName);
	FILE *f = fopen (fileName,"a");
	for(int i = 0; i<max_pos; i++)
	{
		int curPoints = points[position[i]-1];
		if (bonusBest==i)
			curPoints+=2;
		if (bonusDamage==i)
			curPoints+=2;
		fprintf(f,"driver-%d,%d,%d,%f,%f,%f\n",i+1,position[i],curPoints,totalTime[i],bestLap[i],damages[i]);
		printf("driver-%d,%d,%d,%f,%f,%f\n",i+1,position[i],curPoints,totalTime[i],bestLap[i],damages[i]);
	}
	fprintf(f,"\n\n\n");
	fclose(f);
}
//std::cout << "car,pos,points,time,bestLap,damages"<< std::endl;  
//std::cout << "champ" << (index+1) <<"," << position <<"," << points[position-1] <<"," << totalTime[index] <<"," << bestLap[index] <<"\t" << damages[index]<< std::endl;
#endif

    if (RESTARTING[index]!=1)
    {

        char line[UDP_MSGLEN];
        sprintf(line,"***shutdown***");
        // Sending the car state to the client
        if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
                   (struct sockaddr *) &clientAddress[index],
                   sizeof(clientAddress[index])) < 0)
            std::cerr << "Error: cannot send shutdown message";
    }
    else
    {
        char line[UDP_MSGLEN];
        sprintf(line,"***restart***");
        // Sending the car state to the client
        if (sendto(listenSocket[index], line, strlen(line) + 1, 0,
                   (struct sockaddr *) &clientAddress[index],
                   sizeof(clientAddress[index])) < 0)
            std::cerr << "Error: cannot send shutdown message";
    }
    RESTARTING[index]=0;
    if (trackSens[index] != NULL)
    {
        delete trackSens[index];
        trackSens[index] = NULL;
    }
	if (focusSens[index] != NULL)//ML
    {
        delete focusSens[index];
        focusSens[index] = NULL;
    }
    if (oppSens[index] != NULL)
    {
        delete oppSens[index];
        oppSens[index] = NULL;
    }
    cleanupTitaBot(index);
    CLOSE(listenSocket[index]);
}


static void cleanupTitaBot(int index)
{
    if (index < 0 || index >= NBBOTS) {
        return;
    }

    if (titaMyCar[index] != NULL) {
        delete titaMyCar[index];
        titaMyCar[index] = NULL;
    }

    if (titaOtherCars[index] != NULL) {
        delete [] titaOtherCars[index];
        titaOtherCars[index] = NULL;
    }

    titaCurrentTime[index] = 0.0;
}

static void cleanupTitaAll(void)
{
    for (int i = 0; i < NBBOTS; i++) {
        cleanupTitaBot(i);
    }

    if (titaTrackDesc != NULL) {
        delete titaTrackDesc;
        titaTrackDesc = NULL;
    }
}


static double segmentCurvature(const tTrackSeg* seg)
{
    if (seg == NULL) {
        return 0.0;
    }

    if (seg->type == TR_STR) {
        return 0.0;
    }

    if (seg->type == TR_LFT) {
        return 1.0 / seg->radius;   // left curve positive
    }

    if (seg->type == TR_RGT) {
        return -1.0 / seg->radius;  // right curve negative
    }

    return 0.0;
}

static double lookaheadCurvature(const tCarElt* car, double lookaheadDist)
{
    tTrackSeg* seg = car->_trkPos.seg;

    if (seg == NULL) {
        return 0.0;
    }

    double distanceLeft = lookaheadDist;
    double remainingInSeg = seg->length - car->_trkPos.toStart;

    double weightedCurvature = 0.0;
    double totalDistance = 0.0;

    while (distanceLeft > 0.0 && seg != NULL) {
        double usableLength = remainingInSeg;

        if (usableLength > distanceLeft) {
            usableLength = distanceLeft;
        }

        double kappa = segmentCurvature(seg);

        weightedCurvature += kappa * usableLength;
        totalDistance += usableLength;

        distanceLeft -= usableLength;

        seg = seg->next;

        if (seg != NULL) {
            remainingInSeg = seg->length;
        }
    }

    if (totalDistance <= 0.0) {
        return 0.0;
    }

    return weightedCurvature / totalDistance;
}

static bool sampleTitaPathPoint(
    MyCar* myc,
    Pathfinder* mpf,
    double lookaheadDist,
    double* x,
    double* y
)
{
    if (myc == NULL || mpf == NULL || myc->dynpath == NULL || x == NULL || y == NULL) {
        return false;
    }

    int n = mpf->getnPathSeg();
    if (n <= 0) {
        return false;
    }

    int segId = myc->currentpathsegid;
    double distanceLeft = lookaheadDist;

    if (distanceLeft < 0.0) {
        distanceLeft = 0.0;
    }

    while (true) {
        double segLength = myc->dynpath->getLength(segId);

        if (segLength <= 1e-9) {
            segId = (segId + 1) % n;
            continue;
        }

        if (distanceLeft <= segLength) {
            break;
        }

        distanceLeft -= segLength;
        segId = (segId + 1) % n;
    }

    int nextId = (segId + 1) % n;

    vec2d* p0 = myc->dynpath->getLoc(segId);
    vec2d* p1 = myc->dynpath->getLoc(nextId);

    if (p0 == NULL || p1 == NULL) {
        return false;
    }

    double segLength = myc->dynpath->getLength(segId);
    double t = 0.0;

    if (segLength > 1e-9) {
        t = distanceLeft / segLength;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    *x = p0->x + t * (p1->x - p0->x);
    *y = p0->y + t * (p1->y - p0->y);

    return true;
}

static double lookaheadTitaCurvatureSplineLike(
    MyCar* myc,
    Pathfinder* mpf,
    double lookaheadDist
)
{
    // Derivative step in meters.
    // 2–5 m is usually good. Smaller = noisier, larger = smoother.
    const double h = 3.0;

    double xm, ym;
    double x0, y0;
    double xp, yp;

    // Use points at s-h, s, s+h along the Tita/reference path.
    if (!sampleTitaPathPoint(myc, mpf, lookaheadDist - h, &xm, &ym)) {
        return 0.0;
    }

    if (!sampleTitaPathPoint(myc, mpf, lookaheadDist, &x0, &y0)) {
        return 0.0;
    }

    if (!sampleTitaPathPoint(myc, mpf, lookaheadDist + h, &xp, &yp)) {
        return 0.0;
    }

    // Since h is distance along the path, this approximates derivatives wrt arc length s.
    double dx  = (xp - xm) / (2.0 * h);
    double dy  = (yp - ym) / (2.0 * h);

    double ddx = (xp - 2.0 * x0 + xm) / (h * h);
    double ddy = (yp - 2.0 * y0 + ym) / (h * h);

    double denom = pow(dx * dx + dy * dy, 1.5);
    if (denom <= 1e-12) {
        return 0.0;
    }

    double kappa = (dx * ddy - dy * ddx) / denom;

    if (!isfinite(kappa)) {
        return 0.0;
    }

    return kappa;
}

double normRand(double avg,double std)
{
	 double x1, x2, w, y1, y2;

	    do {
	            x1 = 2.0 * rand()/(double(RAND_MAX)) - 1.0;
	            x2 = 2.0 * rand()/(double(RAND_MAX)) - 1.0;
	            w = x1 * x1 + x2 * x2;
	    } while ( w >= 1.0 );

	    w = sqrt( (-2.0 * log( w ) ) / w );
	    y1 = x1 * w;
	    y2 = x2 * w;
	    return y1*std + avg;
}
