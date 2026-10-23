/*
 *
 * FocalTech TouchScreen driver.
 *
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd., all rights reserved.
 * Copyright (C) 2020 XiaoMi, Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

/************************************************************************
*
* File Name: focaltech_spi.c
*
*    Author: FocalTech Driver Team
*
*   Created: 2018-11-17
*
*  Abstract: spi communication with TP, protocol v1 (status, command and
*            data packages), the one the FT8719 speaks. The V4.2 core only
*            ships the v2 bus (focaltech_spi_v2.c); this file gives the v1
*            framing of the Xiaomi chime driver (Focaltech V3.2) the V4.2
*            bus interface and SPI driver.
*
*   Version: v1.1
*
* Revision History:
*
************************************************************************/

/*****************************************************************************
* Included header files
*****************************************************************************/
#include "focaltech_core.h"

/*****************************************************************************
* Private constant and macro definitions using #define
*****************************************************************************/
#define STATUS_PACKAGE              0x05
#define COMMAND_PACKAGE             0xC0
#define DATA_PACKAGE                0x3F
#define BUSY_QUERY_TIMEOUT          100
#define BUSY_QUERY_DELAY            150 /* unit: us */
#define CS_HIGH_DELAY               150 /* unit: us */
#define DELAY_AFTER_FIRST_BYTE      30
#define SPI_HEADER_LENGTH           4

#define DATA_CRC_EN                 0x20
#define WRITE_CMD                   0x00
#define READ_CMD                    (0x80 | DATA_CRC_EN)

#define CD_PACKAGE_BUFLEN           1

/*****************************************************************************
* functions body
*****************************************************************************/
/* spi interface */
static int fts_spi_transfer(u8 *tx_buf, u8 *rx_buf, u32 len)
{
    int ret = 0;
    struct spi_device *spi = fts_data->spi;
    struct spi_message msg;
    struct spi_transfer xfer[2];

    if (!spi || !tx_buf || !rx_buf || !len) {
        FTS_ERROR("spi_device/tx_buf/rx_buf/len(%d) is invalid", len);
        return -EINVAL;
    }

    memset(&xfer[0], 0, sizeof(struct spi_transfer));
    memset(&xfer[1], 0, sizeof(struct spi_transfer));

    spi_message_init(&msg);
    xfer[0].tx_buf = &tx_buf[0];
    xfer[0].rx_buf = &rx_buf[0];
    xfer[0].len = 1;
    xfer[0].delay_usecs = DELAY_AFTER_FIRST_BYTE;
    spi_message_add_tail(&xfer[0], &msg);

    if (len > CD_PACKAGE_BUFLEN) {
        xfer[1].tx_buf = &tx_buf[CD_PACKAGE_BUFLEN];
        xfer[1].rx_buf = &rx_buf[CD_PACKAGE_BUFLEN];
        xfer[1].len = len - CD_PACKAGE_BUFLEN;
        spi_message_add_tail(&xfer[1], &msg);
    }

    ret = spi_sync(spi, &msg);
    if (ret) {
        FTS_ERROR("spi_sync fail,ret:%d", ret);
        return ret;
    }

    udelay(CS_HIGH_DELAY);
    return ret;
}

static void crckermit(u8 *data, u32 len, u16 *crc_out)
{
    u32 i = 0;
    u32 j = 0;
    u16 crc = 0xFFFF;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x01)
                crc = (crc >> 1) ^ 0x8408;
            else
                crc = (crc >> 1);
        }
    }

    *crc_out = crc;
}

static int rdata_check(u8 *rdata, u32 rlen)
{
    u16 crc_calc = 0;
    u16 crc_read = 0;

    crckermit(rdata, rlen - 2, &crc_calc);
    crc_read = (u16)(rdata[rlen - 1] << 8) + rdata[rlen - 2];
    if (crc_calc != crc_read) {
        return -EIO;
    }

    return 0;
}

static int fts_wait_idle(void)
{
    int ret = 0;
    int i = 0;
    int status = 0xFF;
    int idle_status = 0x01;
    int status_mask = 0x81;
    int retry_timeout = BUSY_QUERY_TIMEOUT;
    u8 *txbuf = fts_data->bus_tx_buf;
    u8 *rxbuf = fts_data->bus_rx_buf;
    u32 txlen = CD_PACKAGE_BUFLEN + 1;

    if (!fts_data->fw_is_running)
        idle_status = 0x00;

    memset(txbuf, 0x00, txlen);
    memset(rxbuf, 0x00, txlen);
    txbuf[0] = STATUS_PACKAGE;
    for (i = 0; i < retry_timeout; i++) {
        udelay(BUSY_QUERY_DELAY);
        ret = fts_spi_transfer(txbuf, rxbuf, txlen);
        if (ret >= 0) {
            status = (int)rxbuf[CD_PACKAGE_BUFLEN];
            if ((status & status_mask) == idle_status) {
                break;
            }
        }
    }

    if (i >= retry_timeout) {
        FTS_ERROR("spi is busy, status:0x%x", status);
        return -EIO;
    }

    return (int)status;
}

static int fts_cmdpkg_wirte(u8 ctrl, u8 *cmd, u32 cmdlen)
{
    int i = 0;
    u8 *txbuf = fts_data->bus_tx_buf;
    u8 *rxbuf = fts_data->bus_rx_buf;
    u32 txlen = 0;

    if ((!cmd) || (!cmdlen)
        || (cmdlen > (FTS_MAX_COMMMAND_LENGTH - SPI_HEADER_LENGTH))) {
        FTS_ERROR("cmd/cmdlen(%d) is invalid", cmdlen);
        return -EINVAL;
    }

    txbuf[0] = COMMAND_PACKAGE;
    txlen = CD_PACKAGE_BUFLEN;
    txbuf[txlen++] = ctrl | (cmdlen & 0x0F);
    for (i = 0; i < cmdlen; i++) {
        txbuf[txlen++] = cmd[i];
    }

    return fts_spi_transfer(txbuf, rxbuf, txlen);
}

static int fts_boot_write(u8 *cmd, u32 cmdlen, u8 *data, u32 datalen)
{
    int ret = 0;
    struct fts_ts_data *ts_data = fts_data;
    u8 *txbuf = NULL;
    u8 *rxbuf = NULL;
    u32 txlen = 0;
    u32 txlen_need = CD_PACKAGE_BUFLEN + SPI_HEADER_LENGTH + datalen;
    u8 tmpcmd[FTS_MAX_COMMMAND_LENGTH] = { 0 };

    if ((!cmd) || (!cmdlen)
        || (cmdlen > (FTS_MAX_COMMMAND_LENGTH - SPI_HEADER_LENGTH))) {
        FTS_ERROR("cmd/cmdlen(%d) is invalid", cmdlen);
        return -EINVAL;
    }

    mutex_lock(&ts_data->bus_lock);
    /* wait spi idle */
    ret = fts_wait_idle();
    if (ret < 0) {
        FTS_ERROR("wait spi idle fail");
        goto err_boot_write;
    }

    /* write cmd */
    memcpy(tmpcmd, cmd, cmdlen);
    if (ts_data->fw_is_running && data && datalen) {
        tmpcmd[cmdlen++] = (datalen >> 8) & 0xFF;
        tmpcmd[cmdlen++] = datalen & 0xFF;
    }
    ret = fts_cmdpkg_wirte(WRITE_CMD, tmpcmd, cmdlen);
    if (ret < 0) {
        FTS_ERROR("command package wirte fail");
        goto err_boot_write;
    }

    /* have data, transfer data */
    if (data && datalen) {
        /* wait spi idle */
        ret = fts_wait_idle();
        if (ret < 0) {
            FTS_ERROR("wait spi idle from cmd fail");
            goto err_boot_write;
        }

        /* write data */
        if (txlen_need > FTS_MAX_BUS_BUF) {
            txbuf = kzalloc(txlen_need, GFP_KERNEL);
            if (NULL == txbuf) {
                FTS_ERROR("txbuf malloc fail");
                ret = -ENOMEM;
                goto err_boot_write;
            }

            rxbuf = kzalloc(txlen_need, GFP_KERNEL);
            if (NULL == rxbuf) {
                FTS_ERROR("rxbuf malloc fail");
                ret = -ENOMEM;
                goto err_boot_write;
            }
        } else {
            txbuf = ts_data->bus_tx_buf;
            rxbuf = ts_data->bus_rx_buf;
            memset(txbuf, 0x00, txlen_need);
            memset(rxbuf, 0x00, txlen_need);
        }

        txbuf[0] = DATA_PACKAGE;
        txlen = CD_PACKAGE_BUFLEN + datalen;
        memcpy(txbuf + CD_PACKAGE_BUFLEN, data, datalen);

        ret = fts_spi_transfer(txbuf, rxbuf, txlen);
        if (ret < 0) {
            FTS_ERROR("spi_transfer(wirte) fail");
        }
    }

err_boot_write:
    if (data && (txlen_need > FTS_MAX_BUS_BUF)) {
        kfree_safe(txbuf);
        kfree_safe(rxbuf);
    }

    mutex_unlock(&ts_data->bus_lock);
    return ret;
}

int fts_write(u8 *writebuf, u32 writelen)
{
    u8 *cmd = NULL;
    u32 cmdlen = 0;
    u8 *data = NULL;
    u32 datalen = 0;

    if (!writebuf || !writelen) {
        FTS_ERROR("writebuf/len is invalid");
        return -EINVAL;
    }

    if (1 == writelen) {
        cmd = writebuf;
        cmdlen = 1;
        data = NULL;
        datalen = 0;
    } else {
        cmd = writebuf;
        cmdlen = 1;
        if (!fts_data->fw_is_running) {
            /* romboot commands carry their address and length in the command */
            if ((cmd[0] == 0xAE) || (cmd[0] == 0x85) || (cmd[0] == 0xF2)) {
                cmdlen = 6;
            } else if (cmd[0] == 0xCC) {
                cmdlen = 7;
            }
        }
        data = writebuf + cmdlen;
        datalen = writelen - cmdlen;
    }

    return fts_boot_write(&cmd[0], cmdlen, data, datalen);
}

int fts_write_reg(u8 addr, u8 value)
{
    return fts_boot_write(&addr, 1, &value, 1);
}

int fts_read(u8 *cmd, u32 cmdlen, u8 *data, u32 datalen)
{
    int ret = 0;
    struct fts_ts_data *ts_data = fts_data;
    u8 *txbuf = NULL;
    u8 *rxbuf = NULL;
    u32 txlen = 0;
    u32 txlen_need = CD_PACKAGE_BUFLEN + SPI_HEADER_LENGTH + datalen;
    u8 ctrl = READ_CMD;
    u8 tmpcmd[FTS_MAX_COMMMAND_LENGTH] = { 0 };
    u8 cmdaddr = -1;

    mutex_lock(&ts_data->bus_lock);
    if (cmd && cmdlen) {
        /* wait spi idle */
        ret = fts_wait_idle();
        if (ret < 0) {
            FTS_ERROR("wait spi idle fail");
            goto boot_read_err;
        }

        /* write cmd */
        cmdaddr = cmd[0];
        memcpy(tmpcmd, cmd, cmdlen);
        if (ts_data->fw_is_running) {
            tmpcmd[cmdlen++] = (datalen >> 8) & 0xFF;
            tmpcmd[cmdlen++] = datalen & 0xFF;
        }
        ret = fts_cmdpkg_wirte(ctrl, tmpcmd, cmdlen);
        if (ret < 0) {
            FTS_ERROR("command package wirte fail");
            goto boot_read_err;
        }

        /* wait spi idle */
        ret = fts_wait_idle();
        if (ret < 0) {
            FTS_ERROR("wait spi idle from cmd fail");
            goto boot_read_err;
        }
    }

    if (data && datalen) {
        /* write data */
        if (txlen_need > FTS_MAX_BUS_BUF) {
            txbuf = kzalloc(txlen_need, GFP_KERNEL);
            if (NULL == txbuf) {
                FTS_ERROR("txbuf malloc fail");
                ret = -ENOMEM;
                goto boot_read_err;
            }

            rxbuf = kzalloc(txlen_need, GFP_KERNEL);
            if (NULL == rxbuf) {
                FTS_ERROR("rxbuf malloc fail");
                ret = -ENOMEM;
                goto boot_read_err;
            }
        } else {
            txbuf = ts_data->bus_tx_buf;
            rxbuf = ts_data->bus_rx_buf;
            memset(txbuf, 0x00, txlen_need);
            memset(rxbuf, 0x00, txlen_need);
        }

        txbuf[0] = DATA_PACKAGE;
        txlen = CD_PACKAGE_BUFLEN + datalen;
        if (ctrl & DATA_CRC_EN) {
            txlen = txlen + 2;
        }
        ret = fts_spi_transfer(txbuf, rxbuf, txlen);
        if (ret < 0) {
            FTS_ERROR("spi_transfer(read) fail");
            goto boot_read_err;
        }
        memcpy(data, rxbuf + CD_PACKAGE_BUFLEN, datalen);
        /* crc check */
        if (ctrl & DATA_CRC_EN) {
            ret = rdata_check(rxbuf + CD_PACKAGE_BUFLEN,
                              txlen - CD_PACKAGE_BUFLEN);
            if (ret < 0) {
                FTS_INFO("read data(addr:%x) crc check incorrect,in %s mode",
                         cmdaddr, ts_data->fw_is_running ? "fw" : "boot");
                goto boot_read_err;
            }
        }
    }

boot_read_err:
    if (data && (txlen_need > FTS_MAX_BUS_BUF)) {
        kfree_safe(txbuf);
        kfree_safe(rxbuf);
    }

    mutex_unlock(&ts_data->bus_lock);
    return ret;
}

int fts_read_reg(u8 addr, u8 *value)
{
    return fts_read(&addr, 1, value, 1);
}

/* raw full duplex transfer, for the apk debug channel (focaltech_ex_fun.c) */
int fts_bus_transfer_direct(u8 *writebuf, u32 writelen, u8 *readbuf, u32 readlen)
{
    int ret = 0;
    struct fts_ts_data *ts_data = fts_data;
    u8 *txbuf = NULL;
    u8 *rxbuf = NULL;
    bool read_cmd = (readbuf && readlen) ? 1 : 0;
    u32 txlen = (read_cmd) ? readlen : writelen;

    if (!writebuf || !writelen || (writelen > txlen)) {
        FTS_ERROR("writebuf/len(%d,%d) is invalid", writelen, txlen);
        return -EINVAL;
    }

    mutex_lock(&ts_data->bus_lock);
    if (txlen > FTS_MAX_BUS_BUF) {
        txbuf = kzalloc(txlen, GFP_KERNEL);
        if (NULL == txbuf) {
            FTS_ERROR("txbuf malloc fail");
            ret = -ENOMEM;
            goto err_spi_dir;
        }

        rxbuf = kzalloc(txlen, GFP_KERNEL);
        if (NULL == rxbuf) {
            FTS_ERROR("rxbuf malloc fail");
            ret = -ENOMEM;
            goto err_spi_dir;
        }
    } else {
        txbuf = ts_data->bus_tx_buf;
        rxbuf = ts_data->bus_rx_buf;
        memset(txbuf, 0x0, txlen);
        memset(rxbuf, 0x0, txlen);
    }

    memcpy(txbuf, writebuf, writelen);
    ret = fts_spi_transfer(txbuf, rxbuf, txlen);
    if (ret < 0) {
        FTS_ERROR("direct transfer(addr:%x) fail,ret:%d", txbuf[0], ret);
        goto err_spi_dir;
    }

    if (read_cmd) {
        memcpy(readbuf, rxbuf, txlen);
    }

    ret = 0;
err_spi_dir:
    if (txlen > FTS_MAX_BUS_BUF) {
        kfree_safe(txbuf);
        kfree_safe(rxbuf);
    }

    mutex_unlock(&ts_data->bus_lock);
    return ret;
}

int fts_bus_configure(struct fts_ts_data *ts_data, u8 *buf, u32 size)
{
    int ret = 0;
    FTS_FUNC_ENTER();
    if (ts_data->spi && buf && (size >= 7)) {
        ts_data->spi->mode = buf[0];
        ts_data->spi->bits_per_word = buf[1];
        ts_data->spi->max_speed_hz = *(u32 *)(buf + 3);
        FTS_INFO("spi,mode=%d,bits=%d,speed=%d", ts_data->spi->mode,
                 ts_data->spi->bits_per_word, ts_data->spi->max_speed_hz);
        ret = spi_setup(ts_data->spi);
        if (ret < 0) {
            FTS_ERROR("spi setup fail,ret:%d", ret);
        }
    }
    FTS_FUNC_EXIT();
    return ret;
}

int fts_bus_set_speed(struct fts_ts_data *ts_data, u32 speed)
{
    int ret = 0;

    if (!ts_data) {
        FTS_ERROR("ts_data is null");
        return -EINVAL;
    }

    mutex_lock(&ts_data->bus_lock);

    if (speed > 0) {
        ts_data->spi->max_speed_hz = speed;
    } else {
        ts_data->spi->max_speed_hz = ts_data->spi_speed;
    }

    ret = spi_setup(ts_data->spi);
    if (ret < 0) {
        FTS_ERROR("spi speed set fail,ret:%d", ret);
    }

    mutex_unlock(&ts_data->bus_lock);
    return ret;
}

/*****************************************************************************
* TP Driver
*****************************************************************************/
static int fts_ts_probe(struct spi_device *spi)
{
    int ret = 0;
    struct fts_ts_data *ts_data = NULL;

    FTS_INFO("Touch Screen(SPI BUS, protocol v1) driver probe...");
    spi->mode = SPI_MODE_1;
    spi->bits_per_word = 8;
    ret = spi_setup(spi);
    if (ret < 0) {
        FTS_ERROR("spi setup fail");
        return ret;
    }

    /* malloc memory for global struct variable */
    ts_data = (struct fts_ts_data *)kzalloc(sizeof(*ts_data), GFP_KERNEL);
    if (!ts_data) {
        FTS_ERROR("allocate memory for fts_data fail");
        return -ENOMEM;
    }

    ts_data->spi = spi;
    ts_data->dev = &spi->dev;
    ts_data->log_level = 1;
    ts_data->bus_type = BUS_TYPE_SPI;
    ts_data->bus_ver = BUS_VER_DEFAULT;
    spi_set_drvdata(spi, ts_data);
    ts_data->spi_speed = spi->max_speed_hz;

    ret = fts_ts_probe_entry(ts_data);
    if (ret) {
        if (ret != -EPROBE_DEFER)
            FTS_ERROR("Touch Screen(SPI BUS) driver probe fail");
        spi_set_drvdata(spi, NULL);
        kfree_safe(ts_data);
        return ret;
    }

    FTS_INFO("Touch Screen(SPI BUS) driver probe successfully");
    return 0;
}

static int fts_ts_remove(struct spi_device *spi)
{
    struct fts_ts_data *ts_data = spi_get_drvdata(spi);
    FTS_FUNC_ENTER();
    if (ts_data) {
        fts_ts_remove_entry(ts_data);
        spi_set_drvdata(spi, NULL);
        kfree_safe(ts_data);
    }
    FTS_FUNC_EXIT();
    return 0;
}

static void fts_ts_shutdown(struct spi_device *spi)
{
    struct fts_ts_data *ts_data = spi_get_drvdata(spi);
    FTS_FUNC_ENTER();
    if (ts_data) {
        fts_ts_remove_entry(ts_data);
        spi_set_drvdata(spi, NULL);
        kfree_safe(ts_data);
    }
    FTS_FUNC_EXIT();
}

#if IS_ENABLED(CONFIG_PM) && FTS_PATCH_COMERR_PM
static int fts_pm_suspend(struct device *dev)
{
    struct fts_ts_data *ts_data = dev_get_drvdata(dev);

    FTS_INFO("system enters into pm_suspend");
    ts_data->pm_suspend = true;
    reinit_completion(&ts_data->pm_completion);
    return 0;
}

static int fts_pm_resume(struct device *dev)
{
    struct fts_ts_data *ts_data = dev_get_drvdata(dev);

    FTS_INFO("system resumes from pm_suspend");
    ts_data->pm_suspend = false;
    complete(&ts_data->pm_completion);
    return 0;
}

static const struct dev_pm_ops fts_dev_pm_ops = {
    .suspend = fts_pm_suspend,
    .resume = fts_pm_resume,
};
#endif

static const struct spi_device_id fts_ts_id[] = {
    {FTS_DRIVER_NAME, 0},
    {},
};
static const struct of_device_id fts_dt_match[] = {
    {.compatible = "focaltech,fts", },
    {},
};
MODULE_DEVICE_TABLE(of, fts_dt_match);

static struct spi_driver fts_ts_spi_driver = {
    .probe = fts_ts_probe,
    .remove = fts_ts_remove,
    .shutdown = fts_ts_shutdown,
    .driver = {
        .name = FTS_DRIVER_NAME,
        .owner = THIS_MODULE,
#if IS_ENABLED(CONFIG_PM) && FTS_PATCH_COMERR_PM
        .pm = &fts_dev_pm_ops,
#endif
        .of_match_table = of_match_ptr(fts_dt_match),
        .probe_type = PROBE_PREFER_ASYNCHRONOUS,
    },
    .id_table = fts_ts_id,
};

static int __init fts_ts_spi_init(void)
{
    int ret = 0;

    FTS_FUNC_ENTER();
    ret = spi_register_driver(&fts_ts_spi_driver);
    if ( ret < 0 ) {
        FTS_ERROR("Focaltech touch screen driver init failed!");
    }
    FTS_FUNC_EXIT();
    return ret;
}

static void __exit fts_ts_spi_exit(void)
{
    spi_unregister_driver(&fts_ts_spi_driver);
}

/* after the display driver, which registers the panel the notifier hangs on */
late_initcall(fts_ts_spi_init);
module_exit(fts_ts_spi_exit);

MODULE_AUTHOR("FocalTech Driver Team");
MODULE_DESCRIPTION("FocalTech Touchscreen Driver(SPI)");
MODULE_LICENSE("GPL v2");
