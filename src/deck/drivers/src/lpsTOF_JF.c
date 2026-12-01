/* lpsTOF_JF.c : SS-TWR pair-a-pair (chaque Crazyflie est initiateur ET repondeur) */

#include <string.h>
#include <math.h>

#include "lpsTOF_JF.h"
#include "locodeck.h"          /* si packet_t est inconnu : ajouter #include "mac.h" */

#include "FreeRTOS.h"
#include "task.h"
#include "mac.h"

#include "log.h"
#include "debug.h"
#include "stabilizer_types.h"
#include "physicalConstants.h"

#define P2P_DEBUG                0     /* 1 : affiche les mesures dans la console du client */
#define P2P_USE_CLOCK_CORRECTION 1     /* 0 si dwSpiRead ne compile pas (voir notes) */

/* ---- Parametres ------------------------------------------------------------ */
#define POLL_KNOWN_PERIOD_MS   100
#define DISCOVER_PERIOD_MS   10000
#define RESP_WAIT_MS            10
#define TX_WATCHDOG_MS           5
#define RESP_DELAY_UUS        1100     /* poll recu -> reponse emise ; a ajuster */
#define MAX_NEIGHBORS            6     /* = nombre de voisins visibles dans les logs */

#define TARGET_ALL            0xFFFF
#define FUNC_POLL             0xE0
#define FUNC_RESP             0xE1
#define FUNC_DISTANCE         0xE2

#define P_FUNC 0
#define P_SEQ  1
#define P_DATA 2                       /* RESP : pollRx(4) respTx(4) ; DIST : cm(4) */

#define ADDR(id16)  (0xbccf000000000000ULL | (uint64_t)(id16))
#define AD_HALF     ((uint64_t)LOCODECK_ANTENNA_DELAY / 2)

#define FREQ_OFFSET_MULTIPLIER           (998.4e6 / 2.0 / 1024.0 / 131072.0)
#define HERTZ_TO_PPM_MULTIPLIER_CHAN_5   (-1.0e6 / 6489.6e6)

#define MAYBE_UNUSED __attribute__((unused))
#define DEBUG_MODE "TOF_JF"
#define STEP(n) do { DEBUG_PRINT("step %d\n", n); consoleFlush(); } while(0)

/* ---- Etat ------------------------------------------------------------------ */
static packet_t txPacket;
static uint16_t myId;
static uint8_t  seq;

static dwTime_t pollTx;
static uint8_t  lastTx;
static bool     txPending;
static TickType_t txStartTick;

static bool       awaiting;
static uint16_t   pollTarget;
static TickType_t respDeadline;

static bool       needRxStart;
static bool       passActive;
static uint8_t    passIdx;
static TickType_t nextDisc, nextPass;

static uint16_t nbId[MAX_NEIGHBORS];
static float    nbDist[MAX_NEIGHBORS];
static uint8_t  nbCount;

/* Dernier rapport recu d'une autre carte (src a mesure la distance src-dest) */
static uint16_t remoteSrc, remoteDst;
static float    remoteDist;

static uint32_t txCount, rxRespCount;

typedef struct __attribute__((packed))
{
    uint16_t fcf;
    uint8_t seq;
    uint16_t pan;
    uint16_t destAddress;
    uint16_t sourceAddress;
    uint8_t payload[32];
} packet16_t;


/* En-tête MDEK */
#define MAC16_HEADER_LEN 9
#define MAC16_FUNC_IDX   9
#define MAC16_SEQ_IDX    2
#define MAC16_DATA_IDX   10
#define MAC16_PAN         0x2907

#define MAC16_POLL_LEN    10
#define MAC16_RESP_LEN    18
#define MAC16_DIST_LEN    14

static uint8_t txFrame[32];
static uint8_t rxFrame[64];

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = value & 0xFF;
    p[1] = (value >> 8) & 0xFF;
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void initFrame(uint16_t dest, uint8_t func, uint8_t frameSeq)
{
    memset(txFrame, 0, sizeof(txFrame));

    txFrame[0] = 0x41;
    txFrame[1] = 0x88;
    txFrame[2] = frameSeq;

    put16(&txFrame[3], MAC16_PAN);
    put16(&txFrame[5], dest);
    put16(&txFrame[7], myId);

    txFrame[9] = func;
}

/* ---- Utilitaires ----------------------------------------------------------- */
static bool isDue(TickType_t t)        { return (int32_t)(xTaskGetTickCount() - t) >= 0; }
static uint32_t untilTick(TickType_t t){ int32_t d = (int32_t)(t - xTaskGetTickCount()); return d > 0 ? (uint32_t)d : 0; }

static void rxStart(dwDevice_t *dev)
{
  dwNewReceive(dev);
  dwSetDefaults(dev);
  dwStartReceive(dev);
}

static int nbIndex(uint16_t id)
{
  for (int i = 0; i < nbCount; i++) if (nbId[i] == id) return i;
  return -1;
}

static void nbAdd(uint16_t id)
{
  if (id == myId || id == TARGET_ALL || nbIndex(id) >= 0) return;
  if (nbCount < MAX_NEIGHBORS) {
    nbId[nbCount] = id;
    nbDist[nbCount] = 0.0f;
    nbCount++;
  }
}

static int32_t readCarrier(dwDevice_t *dev)
{
#if P2P_USE_CLOCK_CORRECTION
  uint8_t b[4] = {0, 0, 0, 0};
  dwSpiRead(dev, 0x27, 0x28, b, 3);                /* DRX_CONF : DRX_CAR_INT (21 bits) */
  uint32_t v = b[0] | (b[1] << 8) | (b[2] << 16);
  if (v & 0x100000) v |= 0xFFE00000;
  return (int32_t)v;
#else
  (void)dev;
  return 0;
#endif
}

/* ---- Emission -------------------------------------------------------------- */
static void markTx(uint8_t func)
{
  lastTx = func;
  txPending = true;
  txStartTick = xTaskGetTickCount();
  txCount++;
}

static void sendPoll(dwDevice_t *dev, uint16_t dest)
{
    dwIdle(dev);

    initFrame(dest, FUNC_POLL, ++seq);

    pollTarget = dest;
    awaiting = true;
    respDeadline = xTaskGetTickCount()
                   + pdMS_TO_TICKS(RESP_WAIT_MS);

    markTx(FUNC_POLL);

    dwNewTransmit(dev);
    dwSetDefaults(dev);
    dwSetData(dev, txFrame, MAC16_POLL_LEN);

    dwWaitForResponse(dev, true);
    dwStartTransmit(dev);

    DEBUG_PRINT("TOF_JF: TX POLL target=%04X seq=%u\n",
                dest, seq);
}

static void sendResp(dwDevice_t *dev,
                     uint16_t dest,
                     uint8_t seqRx,
                     const dwTime_t *rxTs)
{
    dwTime_t txTime;

    txTime.full = (rxTs->full
                  + (uint64_t)1100 * 65536ULL)
                  & 0xFFFFFFFE00ULL;

    uint32_t pollRx32 = (uint32_t)(rxTs->full - AD_HALF);
    uint32_t respTx32 = (uint32_t)(txTime.full + AD_HALF);

    initFrame(dest, FUNC_RESP, seqRx);

    memcpy(&txFrame[10], &pollRx32, 4);
    memcpy(&txFrame[14], &respTx32, 4);

    markTx(FUNC_RESP);

    dwNewTransmit(dev);
    dwSetDefaults(dev);
    dwSetData(dev, txFrame, MAC16_RESP_LEN);

    dwSetTxRxTime(dev, txTime);
    dwWaitForResponse(dev, false);
    dwStartTransmit(dev);
}

static void sendDistance(dwDevice_t *dev,
                         uint16_t dest,
                         int32_t cm)
{
    dwIdle(dev);

    initFrame(dest, FUNC_DISTANCE, ++seq);

    memcpy(&txFrame[10], &cm, 4);

    markTx(FUNC_DISTANCE);

    dwNewTransmit(dev);
    dwSetDefaults(dev);
    dwSetData(dev, txFrame, MAC16_DIST_LEN);

    dwWaitForResponse(dev, false);
    dwStartTransmit(dev);
}

/* ---- Reception ------------------------------------------------------------- */
static void onReceived(dwDevice_t *dev)
{
    int len = dwGetDataLength(dev);

    if (len < MAC16_HEADER_LEN + 1 ||
        len > (int)sizeof(rxFrame)) {
        rxStart(dev);
        return;
    }

    memset(rxFrame, 0, sizeof(rxFrame));
    dwGetData(dev, rxFrame, len);

    /* Vérification de l'en-tête IEEE 802.15.4 */
    if (rxFrame[0] != 0x41 ||
        rxFrame[1] != 0x88 ||
        get16(&rxFrame[3]) != MAC16_PAN) {
        rxStart(dev);
        return;
    }

    uint16_t dest = get16(&rxFrame[5]);
    uint16_t src  = get16(&rxFrame[7]);
    uint8_t func  = rxFrame[9];
    uint8_t rxSeq = rxFrame[2];

    bool forMe = (dest == myId);
    bool bcast = (dest == TARGET_ALL);
    bool txStarted = false;

    if (src == myId) {
        rxStart(dev);
        return;
    }

    DEBUG_PRINT("TOF_JF: RX func=%02X src=%04X dest=%04X\n",
                func, src, dest);

    if (func == FUNC_POLL && (forMe || bcast)) {
        dwTime_t rxTs;
        dwGetReceiveTimestamp(dev, &rxTs);

        sendResp(dev, src, rxSeq, &rxTs);
        nbAdd(src);
        txStarted = true;
    }

    else if (func == FUNC_RESP &&
             forMe &&
             awaiting &&
             (pollTarget == TARGET_ALL || pollTarget == src) &&
             len >= MAC16_RESP_LEN) {

        dwTime_t rxTs;
        dwGetReceiveTimestamp(dev, &rxTs);

        int32_t carrier = readCarrier(dev);

        uint32_t pollRx32, respTx32;

        memcpy(&pollRx32, &rxFrame[10], 4);
        memcpy(&respTx32, &rxFrame[14], 4);

        uint32_t respRx32 = (uint32_t)(rxTs.full - AD_HALF);

        int32_t rtdInit =
            (int32_t)(respRx32 - (uint32_t)pollTx.full);

        int32_t rtdResp =
            (int32_t)(respTx32 - pollRx32);

        double ratio =
            carrier * (FREQ_OFFSET_MULTIPLIER *
            HERTZ_TO_PPM_MULTIPLIER_CHAN_5 / 1.0e6);

        double tofTicks =
            ((double)rtdInit -
             (double)rtdResp * (1.0 - ratio)) / 2.0;

        double d = tofTicks / LOCODECK_TS_FREQ
                   * SPEED_OF_LIGHT;

        if (d < 0.0) d = 0.0;

        awaiting = false;
        rxRespCount++;

        nbAdd(src);

        int idx = nbIndex(src);
        if (idx >= 0) {
            nbDist[idx] = (float)d;
        }

        DEBUG_PRINT("TOF_JF: DIST %04X -> %04X : %.2f m\n",
                    myId, src, d);

        sendDistance(dev, src,
                     (int32_t)(d * 100.0 + 0.5));

        txStarted = true;
    }

    else if (func == FUNC_DISTANCE &&
             forMe &&
             len >= MAC16_DIST_LEN) {

        int32_t cm;
        memcpy(&cm, &rxFrame[10], 4);

        nbAdd(src);
        remoteSrc = src;
        remoteDst = myId;
        remoteDist = cm / 100.0f;

        DEBUG_PRINT("TOF_JF: DIST RX %04X -> %04X : %.2f m\n",
                    src, myId, (double)remoteDist);
    }

    if (!txStarted) {
        rxStart(dev);
    }
}

/* ---- Planification (equivalent de la boucle de ss_initiator_task_function) --- */
static uint32_t schedule(dwDevice_t *dev)
{
  TickType_t now = xTaskGetTickCount();

  if (needRxStart) {
    needRxStart = false;
    rxStart(dev);
  }

  if (txPending) {
    if ((int32_t)(now - txStartTick) > (int32_t)pdMS_TO_TICKS(TX_WATCHDOG_MS)) {
      /* emission jamais partie (ex. reponse differee trop tardive) : on repart a l'ecoute */
      txPending = false;
      awaiting = false;
      dwIdle(dev);
      rxStart(dev);
    } else {
      return 1;
    }
  }

  if (awaiting) {
    if (!isDue(respDeadline)) return untilTick(respDeadline);
    awaiting = false;
  }

  if (isDue(nextDisc)) {
    nextDisc = now + pdMS_TO_TICKS(DISCOVER_PERIOD_MS);
    nextPass = now + pdMS_TO_TICKS(POLL_KNOWN_PERIOD_MS);
    passActive = false;
    sendPoll(dev, TARGET_ALL);
    return pdMS_TO_TICKS(RESP_WAIT_MS);
  }

  if (!passActive && isDue(nextPass)) {
    nextPass = now + pdMS_TO_TICKS(POLL_KNOWN_PERIOD_MS);
    if (nbCount > 0) {
      passActive = true;
      passIdx = 0;
    }
  }

  if (passActive) {
    if (passIdx < nbCount) {
      sendPoll(dev, nbId[passIdx++]);
      return pdMS_TO_TICKS(RESP_WAIT_MS);
    }
    passActive = false;
  }

  uint32_t w1 = untilTick(nextDisc);
  uint32_t w2 = untilTick(nextPass);
  uint32_t w = (w1 < w2) ? w1 : w2;
  return (w > 50) ? 50 : w;
}

static uint32_t onEvent(dwDevice_t *dev, uwbEvent_t event)
{
  switch (event) {

    case eventPacketReceived:
      onReceived(dev);
      return 0;

    case eventPacketSent:
      DEBUG_PRINT("TOF_JF: TX done func=%02X\n", lastTx);
      txPending = false;

      if (lastTx == FUNC_POLL) {
        dwTime_t t;
        dwGetTransmitTimestamp(dev, &t);
        pollTx.full = t.full + AD_HALF;
      } else {
        rxStart(dev);
      }
      return 0;

    case eventTimeout:
      return schedule(dev);

    case eventReceiveTimeout:
    case eventReceiveFailed:
      awaiting = false;
      rxStart(dev);
      return pdMS_TO_TICKS(50);

    default:
      return pdMS_TO_TICKS(50);
  }
}

static void init(dwDevice_t *dev)
{
  DEBUG_PRINT("TOF_JF: init start\n");

  /* Identifiant unique du STM32F405 */
  volatile uint32_t *uid = (volatile uint32_t *)0x1FFF7A10;

  uint32_t x = uid[0] ^ uid[1] ^ uid[2];

  myId = (uint16_t)(x ^ (x >> 16));

  if (myId == TARGET_ALL) {
    myId = 0xFFFE;
  }

  /* Initialisation du paquet */
  memset(&txPacket, 0, sizeof(txPacket));
  MAC80215_PACKET_INIT(txPacket, MAC802154_TYPE_DATA);
  txPacket.pan = 0xbccf;

  /* Réinitialisation des mesures */
  memset(&pollTx, 0, sizeof(pollTx));

  memset(nbId, 0, sizeof(nbId));
  memset(nbDist, 0, sizeof(nbDist));

  nbCount = 0;
  seq = 0;

  awaiting = false;
  txPending = false;
  passActive = false;
  passIdx = 0;

  pollTarget = TARGET_ALL;

  remoteSrc = 0;
  remoteDst = 0;
  remoteDist = 0.0f;

  txCount = 0;
  rxRespCount = 0;

  /* Planification des premières transmissions */
  TickType_t now = xTaskGetTickCount();

  nextDisc = now + pdMS_TO_TICKS(500 + (myId % 500));

  nextPass = nextDisc + pdMS_TO_TICKS(POLL_KNOWN_PERIOD_MS);

  /* Réception permanente */
  dwSetReceiveWaitTimeout(dev, 0);
  dwCommitConfiguration(dev);

  needRxStart = true;

  DEBUG_PRINT("TOF_JF: init OK, myId=%04X\n", myId);
}

/* Stubs : locodeck.c peut appeler ces fonctions, elles ne doivent pas etre NULL */
static bool isRangingOk(void) { return true; }
static bool getAnchorPosition(const uint8_t anchorId, point_t *position) { return false; }
static uint8_t getAnchorIdList(uint8_t list[], const int maxListSize) { return 0; }
static uint8_t getActiveAnchorIdList(uint8_t list[], const int maxListSize) { return 0; }

uwbAlgorithm_t uwbTOF_JFAlgorithm = {
  .init = init,
  .onEvent = onEvent,
  .isRangingOk = isRangingOk,
  .getAnchorPosition = getAnchorPosition,
  .getAnchorIdList = getAnchorIdList,
  .getActiveAnchorIdList = getActiveAnchorIdList,
};
