// Include this to enable the M5 global instance.
//#include <M5Unified.h>

#include <_m5Core2-only.h>

//#include <MahonyAHRS.h>
#include <_RTC.h>
#include <_OTAUpload.h>
#include <_onPowerDn.h>

#include "LowPassFilterIf.h"
#include "stepConfig.h"
#include "sd-logger.h"
#include "pretty.h"

#include <SdFat.h>

#define LINE Serial.printf("%s:%d \n", __FUNCTION__, __LINE__);

#define CONTINUOUS  1
#define RECORDING_FILTERED      0
#define RECORDING_RAW   1
#define PLAYBACK        0
#define LIVE        0

#define DEBUG_IMU_READ 0
#define ENABLE_CAPTURE_2SD 1


#define DEFAULT_VOLUME 80
#define QUIET_VOLUME   30

#define FLIGHT_LOG "/FLIGHT.LOG"
#define BACKUP1          "/DATA1.BKU"
#define BACKUP2          "/DATA2.BKU"
#define BACKUP3          "/DATA3.BKU"
#define BACKUP4          "/DATA4.BKU"
#define BACKUP5          "/DATA5.BKU"

#if RECORDING_FILTERED
    #define FLIGHT_LEN 2000

    typedef struct
    {
        uint16_t	delayCount;
        float		deltaACC;
        float		iVelocity;
        float		lpVelocity;
        float		aVelocity;
        char		state;
        uint32_t	stepsNow;
    } oneEntry;

#endif

#if RECORDING_RAW
    #define FLIGHT_LEN 1000
    typedef struct
    {
        uint32_t	deltaUs;
        int32_t		accel_m;
        int32_t		accel_x;
        int32_t		accel_y;
        int32_t		accel_z;
        int32_t		gyro_x;
        int32_t		gyro_y;
        int32_t		gyro_z;
    } oneEntry;
    static oneEntry flightRecorder[FLIGHT_LEN];
#endif

typedef class idata
{
public:
    idata()
    {

        max_accel_x = INT16_MIN;
        max_accel_y = INT16_MIN;
        max_accel_z = INT16_MIN;
        max_gyro_x = INT16_MIN;
        max_gyro_y = INT16_MIN;
        max_gyro_z = INT16_MIN;

        min_accel_x = INT16_MAX;
        min_accel_y = INT16_MAX;
        min_accel_z = INT16_MAX;
        min_gyro_x = INT16_MAX;
        min_gyro_y = INT16_MAX;
        min_gyro_z = INT16_MAX;
    };

    union
    {
        struct                                  // for display. It wants an fArray of numbers.
        {
            int16_t daccel_x;
            int16_t accel_y;
            int16_t accel_z;

            int16_t gyro_x;
            int16_t gyro_y;
            int16_t gyro_z;
        };

        int16_t iArray[6];              // display routine wants an fArray.
    };

    int16_t max_accel_x;
    int16_t max_accel_y;
    int16_t max_accel_z;
    int16_t max_gyro_x;
    int16_t max_gyro_y;
    int16_t max_gyro_z;

    int16_t min_accel_x;
    int16_t min_accel_y;
    int16_t min_accel_z;
    int16_t min_gyro_x;
    int16_t min_gyro_y;
    int16_t min_gyro_z;

    int32_t cross_gyro_xy;
    int32_t cross_gyro_yz;
    int32_t cross_gyro_zx;

};

static int flightIndex = 0;
uint32_t bytesNotSavedYet = 0;
uint32_t bytesInFlightRecorder = 0;

// playback vars
uint32_t totalNumRecordsLoaded = 0;
uint32_t currentReadRecordNum = 0;
uint32_t totalNumberEntries; // file size/oneEntry


// Strength of the calibration operation;
// 0: disables calibration.
// 1 is weakest and 255 is strongest.

static constexpr const uint8_t calDepth = 64;

// This sample code performs calibration by clicking on a button or screen.
// After 10 seconds of calibration, the results are stored in NVS.
// The saved calibration values are loaded at the next startup.
//
// === How to calibration ===
// â€» Calibration method for Accelerometer
//    Change the direction of the main unit by 90 degrees
//     and hold it still for 2 seconds. Repeat multiple times.
//     It is recommended that as many surfaces as possible be on the bottom.
//
// â€» Calibration method for Gyro
//    Simply place the unit on a quiet desk and hold it still.
//    It is recommended that this be done after the accelerometer calibration.
//
// â€» Calibration method for geomagnetic sensors
//    Rotate the main unit slowly in multiple directions.
//    It is recommended that as many surfaces as possible be oriented to the north.
//
// Values for extremely large attitude changes are ignored.
// During calibration, it is desirable to move the device as gently as possible.


typedef struct text_t  // size of printed text
{
    uint32_t					cHeight1;
    int32_t						topLeftX;
    int32_t						topLeftY;
    int32_t						width;
    int32_t						heigth;
    uint32_t					textForegndC;
    uint32_t					textBackgndC;
    uint32_t					handle;
    uint8_t						tsize;
    char						msg[50];
    uint32_t					fgColor;
    uint32_t					bgColor;
    const lgfx::v1::GFXfont *	font;
};

struct window_t
{
    int32_t		win_topLeftX;
    int32_t		win_topLeftY;
    int32_t		win_width;
    int32_t		win_heigth;
    uint32_t	win_textForegndC;
    uint32_t	win_textBackgndC;
    uint32_t	win_boarderC;
    text_t		tinfo[8];
};

#include <math.h>

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

// Define 3D Coordinate structure
typedef struct
{
    double	x;  // Easting
    double	y;  // Northing
    double	z;  // Altitude (unused for azimuth)
} Point3D;


uint8_t numSensorsInIMU = 2;    // we only have gyro and accel, no compass
uint8_t numItemsPerSensor = 3;  // x, y, z

#define BAR_THICK 18

static constexpr const uint32_t color_tbl[18] =
{
    0xFF0000u, 0xCCCC00u, 0xCC00FFu,
    0xFFCC00u, 0x00FF00u, 0x0088FFu,
    0xFF00CCu, 0x00FFCCu, 0x0000FFu,
    0xFF0000u, 0xCCCC00u, 0xCC00FFu,
    0xFFCC00u, 0x00FF00u, 0x0088FFu,
    0xFF00CCu, 0x00FFCCu, 0x0000FFu,
};

//--------------------------------------------------------------------------------
#define BMI_270 1  // m5 core2

#if BMI_270
    // max range is 32000 in theory. Never seen it. Make it more sensitive
    #define SENSITIVIY 6.0

    static constexpr const float coefficient_tbl[3] = {
        SENSITIVIY / (float)INT16_MAX,                                                                                          //scale ACCEL
        SENSITIVIY / (float)INT16_MAX,                                                                                          //scale GYRO
        SENSITIVIY / 1024.0f                                                                                                    //scale MAGNET
    };
#else
    static constexpr const float coefficient_tbl[3] = { 0.5f,                           //scale GYRO
                                                        (1.0f / 256.0f),                //scale ACCEL
                                                        (1.0f / 1024.0f)                //scale MAGNET
    };

#endif
//--------------------------------------------------------------------------------
template < typename T >
class util
{
public:
    T map(T x, T in_min, T in_max, T out_min, T out_max)
    {
        return ((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min);
    };
};
//--------------------------------------------------------------------------------


static auto &display = (M5.Display);
static window_t graphicWindow;
static window_t textWindow;
static window_t topWindow;

static int prev_xpos[18];
void drawBar(int32_t midLeftX, int32_t midLeftY, int32_t newAcross, int32_t oldAcross, int32_t heigth, uint32_t color)
{
    uint32_t bgcolor = (color >> 3) & 0x1F1F1Fu;

    //Serial.printf("oldAcross = %d newAcross = %d\n", oldAcross, newAcross);

    // oldAcross is non-zero and while new and old are on opposite sides
    if (oldAcross && ((newAcross < 0) != (oldAcross < 0)))
    {
        // zap the old bar as the new bar isn't on this side of the middle line
        display.fillRect(midLeftX, midLeftY, oldAcross, heigth, bgcolor);

        // pretend there was no old-across ever used.
        oldAcross = 0;
    }

    // is there a difference in widths?
    if (oldAcross != newAcross)
    {
        // if new across is to the right of the old across.....
        // draw darkness.
        if ((newAcross > oldAcross) != (newAcross < 0))
            bgcolor = color;

        display.setColor(bgcolor);
        //               |<-right edge X-->|         |<- draw leftwards->|
        display.fillRect(newAcross + midLeftX, midLeftY, oldAcross - newAcross, heigth);
    }
}


//--------------------------------------------------------------
void drawImuStats(const window_t& r, idata &imuData)
{
    int midPointX = r.win_topLeftX + r.win_width / 2;  // move to horizontal center point.
    int topLeftY = r.win_topLeftY;

    int bar_count = numSensorsInIMU * numItemsPerSensor;  //0,1,2 accel xyz  4,5,6 gyro xyz
    int barThick = r.win_heigth / bar_count;

    display.startWrite();

    //Serial.printf("bar_count = %d\n", bar_count);
    // imuDirect.accel[3] + imuDirect.gyro[3] = 6 items

    int barNum;

    for (barNum = 0; barNum < bar_count; ++barNum)
    {
        float xval;

        float coe = coefficient_tbl[barNum / 3] * r.win_width;
        xval = (float)imuData.iArray[barNum] * coe;

        // unclipped values
        //Serial.printf("xval = %.1f(+/- %d) val=%.2f coe=%.2f\n", xval, r.win_width/2, imuData.array[barNum], coefficient_tbl[barNum / 3]);


        int newWidth = xval;
        int oldWidth = prev_xpos[barNum];

        int maxw = r.win_width / 2 - 1;

        // clip raw data to display width
        if (newWidth < -maxw)
            newWidth = -maxw;
        else if (newWidth > maxw)
            newWidth = maxw;

        if (newWidth != oldWidth)
            prev_xpos[barNum] = newWidth;

        drawBar(midPointX,
                topLeftY + barThick * barNum,
                newWidth,
                oldWidth,
                barThick - 1,
                color_tbl[barNum]);
    }

    display.endWrite();
    //Serial.printf("x aph display ends at %d\n", topLeftY + heightY * barNum);
    //Serial.printf("ssss = %d\n", r.rectH);
}


//---------------------------------------------------------------------
void startCalibration(void)
{
    uint8_t waitS = 5;

    Serial.printf("start calibration ... depth = %d of 255\n", calDepth);

    M5.Imu.setCalibration(calDepth,
                          calDepth,
                          calDepth);

    M5.Speaker.setVolume(30);

    for (int i = 0; i < waitS; i++)
    {

        M5.Speaker.tone(800, 100);
        Serial.printf("cal %d of %d\n", i, waitS);
        delay(900);
    }

    M5.Imu.setCalibration(0,    //accel
                          0,    //gyro
                          0     //calDepth
                          );

    M5_LOGW("saving to NVS");

    M5.Imu.saveOffsetToNVS();

    M5.Speaker.setVolume(80);
    M5.Speaker.tone(1000, 100);
    delay(500);
    M5.Speaker.tone(700, 100);
    M5.Speaker.setVolume(30);

    Serial.println("cal ended");
    delay(1000);

}


//-------------------------------------------------------------
void showRect(char *msg, window_t &reader)
{
    M5_LOGW("%s x=%d y=%d w=%d h=%d", msg, reader.win_topLeftX, reader.win_topLeftY, reader.win_width, reader.win_heigth);
}


//-------------------------------------------------------------
void makeWindow(window_t &win, int8_t boarder)
{
    display.fillRect(win.win_topLeftX, win.win_topLeftY,
                     win.win_width, win.win_heigth,
                     win.win_boarderC);

    showRect("in", win);

    // boarder < 0. shrink ... > 0 grow

    win.win_heigth += boarder * 2;
    win.win_width += boarder * 2;
    win.win_topLeftX -= boarder;              // <0 = shrinking,  move in + dir
    win.win_topLeftY -= boarder;

    showRect("out", win);
    #if 1
        display.fillRect(win.win_topLeftX, win.win_topLeftY,
                         win.win_width, win.win_heigth,
                         win.win_textBackgndC);

    #endif
    display.display();
}


//https://github.com/m5stack/M5Stack/blob/master/examples/Advanced/Display/Free_Font_Demo/Free_Font_Demo.ino

#include <TFT_eSPI.h>

#define BIG_FONT   &fonts::FreeSansBold24pt7b
#define TOPIC_FONT &fonts::FreeSansBold9pt7b
#define STATS_FONT &fonts::FreeMono12pt7b

const uint8_t VSPACE = 2;
uint32_t cHeight1;
uint32_t  myDrawString(window_t &window,
                       char *msg,
                       uint32_t topX, uint32_t topY,
                       const lgfx::v1::GFXfont *font,
                       uint8_t size,
                       uint32_t fgColour, uint32_t bgColour
                       )
{
    static uint8_t nextIndex;

    assert(nextIndex < 8);

    if (bgColour != TFT_BLACK)
    {
        M5_LOGW("only TFT_BLACK supported for background");
        bgColour = TFT_BLACK;
    }

    M5.Lcd.setTextColor(fgColour, bgColour);

    M5.Lcd.setTextSize(size);
    M5.Lcd.drawString(msg, topX, topY, font);
    window.tinfo[nextIndex].heigth = M5.Lcd.fontHeight(font) + VSPACE;
    window.tinfo[nextIndex].width = M5.Lcd.textWidth(msg);
    window.tinfo[nextIndex].topLeftX = topX;
    window.tinfo[nextIndex].topLeftY = topY;
    window.tinfo[nextIndex].font = font;
    window.tinfo[nextIndex].tsize = size;
    window.tinfo[nextIndex].bgColor = bgColour;
    window.tinfo[nextIndex].fgColor = fgColour;

    strncpy(window.tinfo[nextIndex].msg, msg, sizeof(window.tinfo[nextIndex].msg));
    window.tinfo[nextIndex].handle = micros();
    display.display();

    nextIndex++;

    return (window.tinfo[nextIndex - 1].handle);
};
uint32_t  myRefreshString(window_t &window, uint32_t handle, char *msg)
{

    int i;
    int cnt = sizeof(window.tinfo) / sizeof(window.tinfo[0]);

    for (i = 0; i < cnt ; i++)
    {
        if (handle == window.tinfo[i].handle)
            break;
    }

    if (i == cnt)
    {
        M5_LOGE("bad handle passed in ... ignoring");
        return (0);
    }

    M5_LOGD("recovered index %d from handle %d", i, handle);
    // if the old and new string are different, erase old.

    M5.Lcd.setTextSize(window.tinfo[i].tsize);

    if (strcmp(msg, window.tinfo[i].msg))
    {
        // erase previous
        M5.Lcd.setTextColor(window.tinfo[i].bgColor, window.tinfo[i].bgColor);

        M5.Lcd.drawString(window.tinfo[i].msg,
                          window.tinfo[i].topLeftX, window.tinfo[i].topLeftY,
                          window.tinfo[i].font);
        M5_LOGD("erase old text \"%s\"", window.tinfo[i].msg);
    }

    //display.display();
    //delay(4000);
    //M5.Lcd.setTextColor(TFT_RED, TFT_BLACK);

    M5.Lcd.setTextColor(window.tinfo[i].fgColor, window.tinfo[i].bgColor);

    M5.Lcd.drawString(msg, window.tinfo[i].topLeftX, window.tinfo[i].topLeftY,
                      window.tinfo[i].font);

    strncpy(window.tinfo[i].msg, msg, sizeof(window.tinfo[i].msg));

    M5_LOGD("paint new \"%s\"", window.tinfo[i].msg);

    display.display();
    return (window.tinfo[i].handle);
};
// ----------------------------------------------------------------------
void xxxxx(void)
{
    LINE;

    // Initialize the SD card.
    if (!sd.begin(SD_CONFIG))
        sd.initErrorHalt(&Serial);

    LINE;

    if (sd.exists("Folder1") || sd.exists("Folder1/file1.txt") ||
        sd.exists("Folder1/File2.txt"))
        error("Please remove existing Folder1, file1.txt, and File2.txt");

    int rootFileCount = 0;

    LINE;

    if (!root.open("/"))
        error("open root");

    LINE;

    while (file.openNext(&root, O_RDONLY))
    {
        if (!file.isHidden())
            rootFileCount++;

        file.close();

        if (rootFileCount > 10)
            error("Too many files in root. Please use an empty SD.");
    }

    if (rootFileCount)
    {
        cout << F("\nPlease use an empty SD for best results.\n\n");
        delay(1000);
    }

    // Create a new folder.
    if (!sd.mkdir("Folder1"))
        error("Create Folder1 failed");

    cout << F("Created Folder1\n");

    // Create a file in Folder1 using a path.
    if (!file.open("Folder1/file1.txt", O_WRONLY | O_CREAT))
        error("create Folder1/file1.txt failed");

    file.close();
    cout << F("Created Folder1/file1.txt\n");

    // Change volume working directory to Folder1.
    if (!sd.chdir("Folder1"))
        error("chdir failed for Folder1.\n");

    cout << F("chdir to Folder1\n");

    // Create File2.txt in current directory.
    if (!file.open("File2.txt", O_WRONLY | O_CREAT))
        error("create File2.txt failed");

    file.close();
    cout << F("Created File2.txt in current directory\n");

    cout << F("\nList of files on the SD.\n");
    sd.ls("/", LS_R);

    // Remove files from current directory.
    if (!sd.remove("file1.txt") || !sd.remove("File2.txt"))
        error("remove failed");

    cout << F("\nfile1.txt and File2.txt removed.\n");

    // Change current directory to root.
    if (!sd.chdir())
        error("chdir to root failed.\n");

    cout << F("\nList of files on the SD.\n");
    sd.ls(LS_R);

    // Remove Folder1.
    if (!sd.rmdir("Folder1"))
        error("rmdir for Folder1 failed\n");

    cout << F("\nFolder1 removed.\n");
    cout << F("\nList of files on the SD.\n");
    sd.ls(LS_R);
    cout << F("Done!\n");
}


//-----------------------------------------------------------------------
uint32_t hLargeTextArea;
uint32_t hSmallTextArea;

#define CONTINUOUS  1
#define RECORDING       1
#define PLAYBACK        0
#define LIVE        0

File hFile;
//-----------------------------------------------------
// ****do not close. this is not your job.
// return number of bytes in flight recorder .
uint32_t flushRecorder(void)
{
    uint32_t ret = 0;

    if (hFile)
    {
        if (flightIndex)         // some still in the pipe.
        {
            bytesNotSavedYet += hFile.write((uint8_t *)flightRecorder, flightIndex * sizeof(oneEntry));
            bytesInFlightRecorder += flightIndex * sizeof(oneEntry);
        }

        Serial.printf("flush additional %d entries to %s\n", flightIndex, FLIGHT_LOG);

        ret = bytesInFlightRecorder;

        bytesNotSavedYet = 0;
        flightIndex = 0;

    }
    else
    {
        Serial.println("hfile handle is null");
    }

    return (ret);
}


//-----------------------------------------------------
void powerdownSave(void)
{
    #if PLAYBACK
        Serial.printf("%s nothing to do in PLAYBACK\n", __FUNCTION__);
        return;

    #endif
    Serial.println(FG_CYAN "closing all files before shutdown" FG_DONE);

    rotateLogs("powerdownSave");

    Serial.println("bye");
}


//-----------------------------------------------------
// used for testing rotation and resume.
void quickSave(void)
{
    #if PLAYBACK
        Serial.printf("%s nothing to do in PLAYBACK\n", __FUNCTION__);
        return;

    #endif

    Serial.printf(FG_CYAN "closing all files before shutdown\n" FG_DONE);

    rotateLogs("quickSave");
}


void rotateLogs(char *msg)
{
    Serial.printf("------- rotateLogs called from %s\n", msg);

    flushRecorder();

    //// List recursively with file sizes and dates
    //sd.ls(&Serial, "/", LS_R | LS_SIZE | LS_DATE);


    listDir(SD, "/", 2);

    #if PLAYBACK
        Serial.printf("%s nothing to do in PLAYBACK\n", __FUNCTION__);
        return;

    #endif

    // cannot move or rename any open file
    if (hFile)
        hFile.close();

    bool bExist = SD.exists(FLIGHT_LOG);

    if (bExist && bytesInFlightRecorder)
    {
        Serial.printf("moving files (byte count =%d\n", bytesInFlightRecorder);
        // hold 5 versions on SD card if flight recorder was written.
        deleteFile(SD, BACKUP5);
        renameFile(SD, BACKUP4, BACKUP5);
        renameFile(SD, BACKUP3, BACKUP4);
        renameFile(SD, BACKUP2, BACKUP3);
        renameFile(SD, BACKUP1, BACKUP2);
        renameFile(SD, FLIGHT_LOG, BACKUP1);
        Serial.printf("%s moved into %s\n", FLIGHT_LOG, BACKUP1);

        listDir(SD, "/", 2);
    }
    else
    {
        Serial.println(FLIGHT_LOG " does not exist or no data written. No rotate");
    }

    hFile = SD.open(FLIGHT_LOG, FILE_WRITE);

    if (hFile)
    {
        Serial.printf("opening %s for writing ... pass\n" FLIGHT_LOG);
        bytesInFlightRecorder = 0;
    }
    else
    {
        Serial.printf("FAILED to open %s ... STOPPING\n", FLIGHT_LOG);
        delay(-1);
    }

    delay(10000);
}


void rotateLogs()
{
    rotateLogs("from callback");
}


//-----------------------------------------------------
void setup(void)
{


    //esp_log_level_set("*", ESP_LOG_ERROR);	// set all components to ERROR level
    esp_log_level_set("*", ESP_LOG_INFO);               // set all components to ERROR level
    esp_log_level_set("wifi", ESP_LOG_WARN);            // enable WARN logs from WiFi stack
    esp_log_level_set("dhcpc", ESP_LOG_INFO);           // enable INFO logs from DHCP client

    //auto cfg = M5.config();
    m5::M5Unified::config_t cfg = M5.config();

    // If you want to use external IMU, write this
    //cfg.external_imu = true;

    M5.begin(cfg);
    Serial.begin(115200);

    _setup_M5();

    // now sd card can be brought up
    _setup_SD(true);            // request format

    const char *name;
    auto imu_type = M5.Imu.getType();

    switch (imu_type)
    {
    case m5::imu_none:
        name = "not found";
        break;

    case m5::imu_sh200q:
        name = "sh200q";
        break;

    case m5::imu_mpu6050:
        name = "mpu6050";
        break;

    case m5::imu_mpu6886:
        name = "mpu6886";
        break;

    case m5::imu_mpu9250:
        name = "mpu9250";
        break;

    case m5::imu_bmi270:
        name = "bmi270";
        numSensorsInIMU = 2;         //gyro and accel, no mag
        break;

    default:
        name = "unknown";
        break;
    }

    if (imu_type == m5::imu_none)
    {
        for (;;)
        {
            Serial.print('.');
            delay(1000);
            assert(0);
        }
    }

    int32_t displayWidth = display.width();
    int32_t displayHeight = display.height();

    if (displayWidth < displayHeight)
    {
        display.setRotation(display.getRotation() ^ 1);
        displayWidth = display.width();
        displayHeight = display.height();
    }

    M5_LOGW("physical display is %d w x %d h\n", displayWidth, displayHeight);

    _setup_RTC();

    int32_t graph_area_h = numSensorsInIMU * numItemsPerSensor * BAR_THICK;
    int32_t text_area_h = displayHeight - graph_area_h;

    float fontsize = 3;

    //Serial.printf("graph height=%d text height = %d\n", graph_area_h, text_area_h);

    display.setTextSize(fontsize);


    topWindow = { 0, 0, displayWidth, displayHeight, TFT_WHITE, TFT_BLACK, TFT_WHITE };

    graphicWindow = { 0, 0, displayWidth, graph_area_h, TFT_RED, TFT_BLACK, TFT_YELLOW };
    textWindow = { 0, graph_area_h + 1, displayWidth, text_area_h, TFT_GREEN, TFT_BLACK, TFT_CYAN };

    // show perimeter of above debug windows.
    display.clear();

    makeWindow(graphicWindow, -5);
    makeWindow(textWindow, -5);


    display.display();

    delay(2000);

    // Read calibration values from NVS.

    M5_LOGW("IMU displayHeight/displayWidth type :%s", name);

    /*
     *      M5_LOGW("checking NVS");
     *  if (M5.Imu.loadOffsetFromNVS())
     *  {
     *      M5_LOGW("Loading data found NVS ... skipping cal");
     *  }
     *  else
     */
    {
        M5_LOGW("Nothing found in NVS");
        startCalibration();
    }



    M5.Lcd.setTextSize(2);

    //https://doc-tft-espi.readthedocs.io/tft_espi/colors/
    M5.Lcd.setTextColor(TFT_GREEN, TFT_BLACK);

    // https://doc-tft-espi.readthedocs.io/tft_espi/datums/
    M5.Lcd.setTextDatum(TC_DATUM);      // center on X

    hLargeTextArea = myDrawString(textWindow, "GO!",
                                  textWindow.win_width / 2, textWindow.win_topLeftY,
                                  BIG_FONT, 2,
                                  TFT_YELLOW, TFT_BLACK);

    M5.Lcd.setTextSize(1);
    hSmallTextArea = myDrawString(textWindow, "ok",
                                  textWindow.win_width / 2, textWindow.win_topLeftY + textWindow.win_heigth * 8 / 10,
                                  STATS_FONT, 1,
                                  TFT_YELLOW, TFT_BLACK);

    setup_onPwrDn();

    set_factoryDefaults();

    M5.Speaker.setVolume(20);

    #if PLAYBACK

        hFile = SD.open(FLIGHT_LOG, FILE_READ);
        Serial.printf(FG_YELLOW "MODE : Playback  FILE=%s\n" FG_DONE, FLIGHT_LOG);
        freadOneBlock();

    #endif

    #if RECORDING || RECORDING_RAW
        #if ENABLE_CAPTURE_2SD
            deleteFile(SD, "/bench.dat");
            rotateLogs("setup");
            hFile = SD.open(FLIGHT_LOG, FILE_WRITE);
            Serial.println("opening for write " FLIGHT_LOG);
            bytesInFlightRecorder = 0;

        #endif
    #endif

    setLongPressCB(powerdownSave);

    setShortPressCB(rotateLogs);



}


static float last_ACC = 0.0;

#define REPORT_AFTER_nSAMPLES 10


#define HIST_LEN 300
static float historyMag[HIST_LEN];
static int historyIndex = 0;
//-----------------------------------------------------
uint32_t freadOneBlock()
{
    totalNumberEntries = hFile.size();          // number of bytes.
    totalNumberEntries /= sizeof(oneEntry);


    int32_t bytesRead = hFile.read((uint8_t *)flightRecorder, FLIGHT_LEN * sizeof(oneEntry));

    if (bytesRead < 0)
    {
        Serial.printf("cannot continue. file %s returns %d on read\n", FLIGHT_LOG, bytesRead);
        delay(-1);
    }

    totalNumRecordsLoaded = bytesRead / sizeof(oneEntry);

    Serial.printf("%s: bytes read %d, records found %d\n", __FUNCTION__, bytesRead, totalNumRecordsLoaded);
    delay(10000);

    currentReadRecordNum = 0;
    return (totalNumRecordsLoaded);
}


bool fgetLine(oneEntry &input)
{
    if (currentReadRecordNum == totalNumRecordsLoaded)
    {

        Serial.println("STOP TO TEST"); delay(-1);

        // exhausted current block, get another if possible.
        if (!freadOneBlock())
            return (false);

        currentReadRecordNum = 0;
    }

    input = flightRecorder[currentReadRecordNum++];
    return (true);
}


//-----------------------------------------------------
//-----------------------------------------------------
bool freadLine(char *dest, uint32_t len)
{

    if (hFile.available())
    {
        String data;
        data = hFile.readStringUntil('\n');
        //Serial.println(data);
        strncpy(dest, data.c_str(), len);
        return (true);
    }

    return (false);
}


//-----------------------------------------------
/*
 *      The device integrates
 * ? 16 bit digital, triaxial accelerometer with ±2g/±4g/±8g/±16g range
 * ? 16 bit digital, triaxial gyroscope with ±125dps/±250dps/±500dps/±1000dps/±2000dps range
 * in a compact standard size LGA mold package, 14 pins, footprint 2.5x3.0mm², height 0.83mm
 * Key features
 * ? Output data rates (ODR): 25 Hz … 6.4 kHz (gyroscope) and 0.78 Hz … 1.6 kHz (accelerometer)
 * ? Programmable low-pass filter (accelerometer | gyroscope): bandwidth 5.5 | 11 … 740 | 751 Hz
 * ? Wide power supply range: Analog VDD 1.71V … 3.6V and independent VDDIO 1.2V…3.6V
 * ? Low current consumption: typ. 685 µA (in full ODR and aliasing free operation)
 * ? Performance mode for gyroscope to minimize noise level: typ. < 7 mdps /vHz.
 * ? Built-in power management unit (PMU) for advanced power management and low power m------
 *
 * In an Inertial Measurement Unit (IMU), DPS stands for degrees per second (°/s),
 * which is the standard unit used by the internal gyroscope to measure angular velocity
 * (how fast an object is rotating around an axis).
 *
 * How It Appears in IMU Specs
 *
 * • Full-Scale Range (e.g., ±250 dps to ±2000 dps).
 * Defines the maximum rotational speed the gyroscope can measure before the signal clips or saturates.
 * Lower ranges (like ±250 dps) are ideal for slow, precise movements,
 * while higher ranges (like ±2000 dps or ±4000 dps) are needed for fast-spinning applications like racing drones or sports analytics.
 *
 * • Sensitivity (dps/LSB).
 *      Indicates how many degrees per second correspond to one step (Least Significant Bit)
 *      in the sensor's digital output.
 *      A smaller dps/LSB value means higher resolution for detecting tiny rotational changes.
 *
 * one lsb count = x degrees/s
 * RFS2000 16.384
 * RFS1000 32.768
 * RFS500  65.536
 * RFS250 131.072
 * RFS125 262.144
 *
 */
bool getImuData(idata &ret)
{

    auto bNewImuData = M5.Imu.update();
    static uint8_t warmup = 100;
    char msg[200];

    if (bNewImuData)
    {

        // Obtain data on the current value of the IMU.
        m5::IMU_Class::imu_data_t hw = M5.Imu.getImuData();

        // bug with BMI270. accel is where gyro is and vicea versa
        // swap now so all consumers don't have to swap.

        #if BMI_270
            auto temp = hw.accel;
            hw.accel = hw.gyro;
            hw.gyro = temp;

            #if 0
                hw.accel.x = 0;
                hw.accel.y = 1;
                hw.accel.z = 2;
                hw.gyro.x = 3;
                hw.gyro.y = 4;
                hw.gyro.z = 5;
            #endif

            if (warmup)                         // toss early samples
            {
                warmup--;
                return (false);
            }

            // hw accel in 3..5
            ret.iArray[0] = M5.Imu.getRawData(3);
            ret.iArray[1] = M5.Imu.getRawData(4);
            ret.iArray[2] = M5.Imu.getRawData(5);

            // hw gyro  in 0..2
            ret.iArray[3] = M5.Imu.getRawData(0);
            ret.iArray[4] = M5.Imu.getRawData(1);
            ret.iArray[5] = M5.Imu.getRawData(2);

            /*
             *
             *                      sprintf(msg, "RAW = %5d %5d %5d %5d %5d %5d\n", ret.iArray[0], ret.iArray[1], ret.iArray[2], ret.iArray[3], ret.iArray[4], ret.iArray[5]);
             *                      Serial.printf("%s", msg);
             *
             *                      sprintf(msg, "A1  x=[ %5d %5d %5d ] y=[ %5d %5d %5d ] z=[ %5d %5d %5d ] \n",
             *                              ret.min_accel_x, ret.daccel_x, ret.max_accel_x,
             *                              ret.min_accel_y, ret.accel_y, ret.max_accel_y,
             *                              ret.min_accel_z, ret.accel_z, ret.max_accel_z);
             *
             *                      Serial.printf("%s", msg);
             *
             *                      sprintf(msg, "G1  x=[ %5d %5d %5d ] y=[ %5d %5d %5d ] z=[ %5d %5d %5d ] \n",
             *                              ret.min_gyro_x, ret.gyro_x, ret.max_gyro_x,
             *                              ret.min_gyro_y, ret.gyro_y, ret.max_gyro_y,
             *                              ret.min_gyro_z, ret.gyro_z, ret.max_gyro_z);
             *                      Serial.printf("%s", msg);
             */

            ret.max_accel_x = max(ret.max_accel_x, ret.daccel_x);
            ret.max_accel_y = max(ret.max_accel_y, ret.accel_y);
            ret.max_accel_z = max(ret.max_accel_z, ret.accel_z);

            ret.min_accel_x = min(ret.min_accel_x, ret.daccel_x);
            ret.min_accel_y = min(ret.min_accel_y, ret.accel_y);
            ret.min_accel_z = min(ret.min_accel_z, ret.accel_z);


            ret.max_gyro_x = max(ret.max_gyro_x, ret.gyro_x);
            ret.max_gyro_y = max(ret.max_gyro_y, ret.gyro_y);
            ret.max_gyro_z = max(ret.max_gyro_z, ret.gyro_z);

            ret.min_gyro_x = min(ret.min_gyro_x, ret.gyro_x);
            ret.min_gyro_y = min(ret.min_gyro_y, ret.gyro_y);
            ret.min_gyro_z = min(ret.min_gyro_z, ret.gyro_z);

            ret.cross_gyro_xy = sqrt((int32_t)ret.gyro_x * (int32_t)ret.gyro_x + (int32_t)ret.gyro_y * (int32_t)ret.gyro_y);
            ret.cross_gyro_yz = sqrt((int32_t)ret.gyro_y * (int32_t)ret.gyro_y + (int32_t)ret.gyro_z * (int32_t)ret.gyro_z);
            ret.cross_gyro_zx = sqrt((int32_t)ret.gyro_z * (int32_t)ret.gyro_z + (int32_t)ret.gyro_x * (int32_t)ret.gyro_x);

            #if DEBUG_IMU_READ
                sprintf(msg, "cross xy= %5d yz = %5d zx = %5d\n",
                        ret.cross_gyro_xy, ret.cross_gyro_yz, ret.cross_gyro_zx);

                Serial.printf("%s", msg);
                sprintf(msg, "A1  x=[ %5d %5d %5d ] y=[ %5d %5d %5d ] z=[ %5d %5d %5d ] \n",
                        ret.min_accel_x, ret.daccel_x, ret.max_accel_x,
                        ret.min_accel_y, ret.accel_y, ret.max_accel_y,
                        ret.min_accel_z, ret.accel_z, ret.max_accel_z);

                Serial.printf("%s", msg);

                sprintf(msg, "G1  x=[ %5d %5d %5d ] y=[ %5d %5d %5d ] z=[ %5d %5d %5d ] \n",
                        ret.min_gyro_x, ret.gyro_x, ret.max_gyro_x,
                        ret.min_gyro_y, ret.gyro_y, ret.max_gyro_y,
                        ret.min_gyro_z, ret.gyro_z, ret.max_gyro_z);
                Serial.printf("%s", msg);

                delay(1000);
            #endif

            return (true);
    }
    else
    {
        return (false);
    }

        #endif
    }
    //-----------------------------------------------------
    void loop(void)
    {
        static uint32_t imuNumReads = 0;
        static uint32_t prev_sec = 0;
        static uint32_t lastNumSteps;
        static uint16_t lastAction = -1;
        static uint32_t keptSteps;
        static uint32_t oldTime;

        static uint32_t lineCtr = 0;

        static float peakAnyPlus = 20;      // typical  plus hard hits go up to 1000
        static float peakAnyMinus = -20;    // typical  minus

        static float peakMagPlus = 0;
        static float peakMagMinus = 99999;

        bool bDecide = false;

        _loop_ota();

        //readPowerButton();
        loop_onPwrDn();

        uint32_t stepsNow = getStepsTaken();

        char msg[40];
        float now_ACC;

        static float velocity = 0.0;

        // if accel below X keep recording next N samples
#define KEEP_mpsS 15        // meters per second per second
#define KEEP_CTR 300        // keep next N samples after accel goes quiet.
        static uint8_t keepRecordingCtr = 0;


        // To update the IMU value, use M5.Imu.update.
        // If a new value is obtained, the return value is non-zero.


        #if RECORDING_RAW
            uint32_t start_time = micros();

IMU_loop:
            static idata someData;
            float magACC;

            if (getImuData(someData))
            {
                drawImuStats(graphicWindow, someData);

                magACC = sqrt(someData.daccel_x * someData.daccel_x +
                              someData.accel_y * someData.accel_y +
                              someData.accel_z * someData.accel_z);

                {
                    char msg[200];
                    /*
                     *                      sprintf(msg, "%8d %8d %8d %8d  -  %8d %8d %8d \n",
                     *                              micros() - start_time,
                     *                              someData.accel_x, someData.accel_y, someData.accel_z,
                     *                              someData.gyro_x,  someData.gyro_y, someData.gyro_z);
                     */
                    uint32_t diffTime = micros() - start_time;

                    sprintf(msg, "ACCEL  %6d x=[ %5d %5d %5d ] y=[ %5d %5d %5d ] z=[ %5d %5d %5d ]\n",
                            diffTime,
                            someData.min_accel_x, someData.daccel_x, someData.max_accel_x,
                            someData.min_accel_y, someData.accel_y, someData.max_accel_y,
                            someData.min_accel_z, someData.accel_z, someData.max_accel_z);

                    Serial.print(msg);

                    sprintf(msg, "GYRO   %6d X=[ %5d %5d %5d ] Y=[ %5d %5d %5d ] Z=[ %5d %5d %5d ]\n\n",
                            diffTime,
                            someData.min_gyro_x, someData.gyro_x, someData.max_gyro_x,
                            someData.min_gyro_y, someData.gyro_y, someData.max_gyro_y,
                            someData.min_gyro_z, someData.gyro_z, someData.max_gyro_z);

                    Serial.print(msg);
                    flightRecorder[flightIndex].deltaUs = micros() - start_time;
                    flightRecorder[flightIndex].accel_m = magACC;

                    flightRecorder[flightIndex].accel_x = someData.daccel_x;
                    flightRecorder[flightIndex].accel_y = someData.accel_y;
                    flightRecorder[flightIndex].accel_z = someData.accel_z;

                    flightRecorder[flightIndex].gyro_x = someData.gyro_x;
                    flightRecorder[flightIndex].gyro_y = someData.gyro_y;
                    flightRecorder[flightIndex].gyro_z = someData.gyro_z;

                    flightIndex++;

                    if (flightIndex == FLIGHT_LEN)
                    {
                        char msg[70];
                        uint32_t k;

                        // NO NO NO
                        // DO NOT PLAY A TONE NEAR A SD WRITE.
                        // Doing so, causes the speaker to permanently cut volume
                        // and setVolume is inoperative.

                        /////M5.Speaker.setVolume(QUIET_VOLUME);
                        /////M5.Speaker.tone(2000, 50);

                        #if ENABLE_CAPTURE_2SD
                            bytesNotSavedYet += hFile.write((uint8_t *)flightRecorder, sizeof(flightRecorder));
                            bytesInFlightRecorder += sizeof(flightRecorder);
                        #else
                            Serial.printf("write to sd stopped until TBD\n");
                        #endif

                        // do I have to worry about packing?
                        assert(sizeof(flightRecorder) == (FLIGHT_LEN * sizeof(oneEntry)));

                        Serial.printf("dump recorder size = %d \n\n", bytesInFlightRecorder);
                        delay(2000);
                        flightIndex = 0;

                        /////M5.Speaker.setVolume(DEFAULT_VOLUME);

                    }
                }
        #endif


        #if LIVE || RECORDING_FILTERED
IMU_loop:

            auto bNewImuData = M5.Imu.update();

            if (bNewImuData)
            {

                // Obtain data on the current value of the IMU.
                m5::IMU_Class::imu_data_t data = M5.Imu.getImuData();

                // bug with BMI270. accel is where gyro is and vicea versa
                // swap now so all consumers don't have to swap.

                #ifdef BMI_270
                    auto temp = data.accel;
                    data.accel = data.gyro;
                    data.gyro = temp;
                #endif

                drawImuStats(graphicWindow, data);

                now_ACC = sqrt(data.accel.x * data.accel.x +
                               data.accel.y * data.accel.y +
                               data.accel.z * data.accel.z);

                if (CONTINUOUS || now_ACC > KEEP_mpsS)
                    keepRecordingCtr = KEEP_CTR;

                // need two samples to make a difference.
                static bool bFirstAcc = true;

                if (bFirstAcc)
                {
                    bFirstAcc = false;
                    last_ACC = now_ACC;
                    return;       // see you next time thru.
                }

                // now_ACC is always postive, are we increasing or decreasing

                float deltaACC = now_ACC - last_ACC;

                last_ACC = now_ACC;

                // velocity will always be positive because we cannot determine direction
                // from an absolute accel value.

                // sometimes it goes a tenth of a point below zero.
                velocity += deltaACC; // dont use time as per integration, doesnt work;

                static bool bArmed;

                if (!bArmed && velocity > 25)
                    bArmed = true;

                if (bArmed && velocity < 10)
                    bArmed = false;

                if (keepRecordingCtr)
                {
                    ////		Serial.printf("%d %8.3f %8.3f\n", bArmed, deltaACC, velocity);
                }

        #endif

        #if PLAYBACK
            oneEntry lineInput;

            if (fgetLine(lineInput))
            {


                now_ACC = lineInput.deltaACC;
                velocity = lineInput.velocity;
                bDecide = lineInput.bArmed;

                Serial.printf("%5d %d %8.3f %8.3f \n", ++lineCtr, bDecide, now_ACC, velocity);

        #endif

        float lpValACC;

        // time in seconds please. is it 5000uS per sample
        lpValACC = run_LP(now_ACC, 5000. / 1000000., 1); // 1 hz lowpass

        #if LIVE
            oldTime = micros();

        #endif


        // rolling history
        memcpy(&historyMag[0], &historyMag[1], (HIST_LEN)*sizeof(historyMag[0]));

        historyMag[HIST_LEN - 1] = now_ACC;

        #if RECORDING_FILTERED

            if (keepRecordingCtr)
            {
                keepRecordingCtr--;

                flightRecorder[flightIndex].bArmed = bArmed;
                flightRecorder[flightIndex].deltaACC = deltaACC;
                flightRecorder[flightIndex++].velocity = velocity;

                if (flightIndex == FLIGHT_LEN)
                {
                    char msg[70];
                    uint32_t k;
                    M5.Speaker.setVolume(50);

                    Serial.println("dump flight recorder to SD");

                    M5.Speaker.tone(2000, 50);

                    bytesNotSavedYet += hFile.write((uint8_t *)flightRecorder, sizeof(flightRecorder));
                    bytesInFlightRecorder += sizeof(flightRecorder);

                    // do I have to worry about packing?
                    assert(sizeof(flightRecorder) == (FLIGHT_LEN * sizeof(oneEntry)));

                    Serial.printf("flight recorder size = %d \n\n", bytesInFlightRecorder);

                    flightIndex = 0;

                    M5.Speaker.setVolume(20);

                }
            }

        #endif



        //----------------------------------------------------------

        // force display small area update every 250mS
        static uint32_t dispTime;

        if (dispTime < millis())
        {
            dispTime = millis() + 250;
            sprintf(msg, "%d=%d%% %s %d", M5.Power.getBatteryVoltage(), M5.Power.getBatteryVoltage() * 100 / 4170, activity2string(lastAction), stepsNow);
            myRefreshString(textWindow, hSmallTextArea, msg);
        }

        // update steps in large window.
        if (lastNumSteps != stepsNow)
        {
            lastNumSteps = stepsNow;
            //sprintf(msg, "bat=%d%%% %s %d", M5.Power.getBatteryVoltage()*100/4170, activity2string(lastAction), stepsNow);
            sprintf(msg, "%d=%d%% %s %d", M5.Power.getBatteryVoltage(), M5.Power.getBatteryVoltage() * 100 / 4170, activity2string(lastAction), stepsNow);
            myRefreshString(textWindow, hSmallTextArea, msg);
        }

        /*
         *              uint16_t actionNow = getActivity();
         *              if (lastAction != actionNow)
         *              {
         *
         *                      if (actionNow == 0)
         *                      {
         *                              keptSteps = lastNumSteps;
         *                              resetStepCtr();
         *                      }
         *                      M5_LOGD("actionNow = %s", activity2string(actionNow));
         *
         *                      lastAction = actionNow;
         *                      //sprintf(msg, "bat=%d%% %s %d", M5.Power.getBatteryVoltage()*100/4170, activity2string(actionNow), lastNumSteps);
         *                      sprintf(msg, "%d=%d%% %s %d", M5.Power.getBatteryVoltage(), M5.Power.getBatteryVoltage()*100/4170, activity2string(lastAction), stepsNow);
         *                      myRefreshString(textWindow, hSmallTextArea, msg);
         *
         *                      sprintf(msg, "%d", keptSteps);
         *                      myRefreshString(textWindow,hLargeTextArea, msg);
         *              }
         */

        ++imuNumReads;
    }


    #if PLAYBACK
        else
        {
            Serial.printf("end of data\n");
            delay(-1);
        }
    #endif

}
