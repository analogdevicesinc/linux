// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2020-2021 Amazon.com, Inc. or its affiliates. All Rights Reserved.
 */

/**
 * DOC: Nitro Enclaves (NE) PCI device driver.
 */

#include <linux/cma.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nitro_enclaves.h>
#include <linux/pci.h>
#include <linux/sizes.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/wait.h>

#include "ne_misc_dev.h"
#include "ne_pci_dev.h"

/**
 * NE_DEFAULT_TIMEOUT_MSECS - Default timeout to wait for a reply from
 *			      the NE PCI device.
 */
#define NE_DEFAULT_TIMEOUT_MSECS	(120000) /* 120 sec */

/**
 * NE_CMD_RETRY_INITIAL_MSECS - Delay before the first retry of a command the
 *				NE PCI device asked to be sent again.
 */
#define NE_CMD_RETRY_INITIAL_MSECS	(10)

/**
 * NE_CMD_RETRY_MAX_MSECS - Upper bound on the delay between two retries of a
 *			    command the NE PCI device asked to be sent again.
 */
#define NE_CMD_RETRY_MAX_MSECS		(160)

/**
 * NE_CMD_RETRY_TOTAL_MSECS - How long after its first refusal a command the
 *			      NE PCI device asks to be sent again may still go
 *			      out, before -EAGAIN is reported to the caller.
 */
#define NE_CMD_RETRY_TOTAL_MSECS	(40000) /* 40 sec */

/**
 * NE_FREE_TIMEOUT_MSECS - How long the driver waits for the reply to
 *			   ENCLAVE_STOP or SLOT_FREE, and how long after a first
 *			   -EAGAIN it sends either again. Scrubbing a large
 *			   enclave can take minutes.
 */
#define NE_FREE_TIMEOUT_MSECS		(600000) /* 10 min */

static const struct pci_device_id ne_pci_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_AMAZON, PCI_DEVICE_ID_NE) },
	{ 0, }
};

MODULE_DEVICE_TABLE(pci, ne_pci_ids);

/**
 * ne_submit_request() - Submit command request to the PCI device based on the
 *			 command type.
 * @pdev:		PCI device to send the command to.
 * @cmd_type:		Command type of the request sent to the PCI device.
 * @cmd_request:	Command request payload.
 * @cmd_request_size:	Size of the command request payload.
 *
 * Context: Process context. This function is called with the ne_pci_dev mutex held.
 */
static void ne_submit_request(struct pci_dev *pdev, enum ne_pci_dev_cmd_type cmd_type,
			      void *cmd_request, size_t cmd_request_size)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	memcpy_toio(ne_pci_dev->iomem_base + NE_SEND_DATA, cmd_request, cmd_request_size);

	iowrite32(cmd_type, ne_pci_dev->iomem_base + NE_COMMAND);
}

/**
 * ne_retrieve_reply() - Retrieve reply from the PCI device.
 * @pdev:		PCI device to receive the reply from.
 * @cmd_reply:		Command reply payload.
 * @cmd_reply_size:	Size of the command reply payload.
 *
 * Context: Process context. This function is called with the ne_pci_dev mutex held.
 */
static void ne_retrieve_reply(struct pci_dev *pdev, struct ne_pci_dev_cmd_reply *cmd_reply,
			      size_t cmd_reply_size)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	memcpy_fromio(cmd_reply, ne_pci_dev->iomem_base + NE_RECV_DATA, cmd_reply_size);
}

/**
 * ne_wait_for_reply() - Wait for a reply of a PCI device command.
 * @pdev:	PCI device for which a reply is waited.
 * @timeout_msecs:	How long to wait for the reply.
 *
 * Context: Process context. This function is called with the ne_pci_dev mutex held.
 * Return:
 * * 0 on success.
 * * Negative return value on failure.
 */
static int ne_wait_for_reply(struct pci_dev *pdev, unsigned int timeout_msecs)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	int rc = -EINVAL;

	/*
	 * TODO: Update to _interruptible and handle interrupted wait event
	 * e.g. -ERESTARTSYS, incoming signals + update timeout, if needed.
	 *
	 * A slot that is being scrubbed holds the reply for minutes, which is
	 * no hung task, so wait idle.
	 */
	rc = wait_event_idle_timeout(ne_pci_dev->cmd_reply_wait_q,
				     atomic_read(&ne_pci_dev->cmd_reply_avail) != 0,
				     msecs_to_jiffies(timeout_msecs));
	if (!rc)
		return -ETIMEDOUT;

	return 0;
}

/**
 * ne_request_unanswered() - Whether a failure left a submitted request in
 *			     flight.
 * @rc:		Failure a command request came back with.
 *
 * A request the device never answered was submitted with whatever the caller
 * put in it, and there is nothing to cancel it with, so a resource whose
 * address is in it may still be written by the device. A caller that has to
 * decide who owns such a resource asks here instead of naming an errno of its
 * own.
 *
 * Every code the wait for a reply can fail a submitted request with belongs
 * here. ne_wait_for_reply() times out, so -ETIMEDOUT is named. A code raised
 * before ne_submit_request(), and a code the device answered with, do not:
 * nothing is in flight in either case. A
 * device that answers one of the codes named here of its own accord lands here
 * too and costs one held resource, which is the side to be wrong on.
 *
 * Return: true if the request may still be in flight.
 */
bool ne_request_unanswered(int rc)
{
	return rc == -ETIMEDOUT;
}

/**
 * ne_cmd_frees_slot() - Whether a command is one of the two that free a slot.
 * @cmd_type:	Command type of the request.
 *
 * Return: true for ENCLAVE_STOP and SLOT_FREE.
 */
static bool ne_cmd_frees_slot(enum ne_pci_dev_cmd_type cmd_type)
{
	return cmd_type == ENCLAVE_STOP || cmd_type == SLOT_FREE;
}

int ne_do_request(struct pci_dev *pdev, enum ne_pci_dev_cmd_type cmd_type,
		  void *cmd_request, size_t cmd_request_size,
		  struct ne_pci_dev_cmd_reply *cmd_reply, size_t cmd_reply_size)
{
	unsigned int delay_msecs = NE_CMD_RETRY_INITIAL_MSECS;
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	unsigned long deadline = 0;
	int rc = -EINVAL;

	if (cmd_type <= INVALID_CMD || cmd_type >= MAX_CMD) {
		dev_err_ratelimited(&pdev->dev, "Invalid cmd type=%u\n", cmd_type);

		return -EINVAL;
	}

	if (!cmd_request) {
		dev_err_ratelimited(&pdev->dev, "Null cmd request for cmd type=%u\n",
				    cmd_type);

		return -EINVAL;
	}

	if (cmd_request_size > NE_SEND_DATA_SIZE) {
		dev_err_ratelimited(&pdev->dev, "Invalid req size=%zu for cmd type=%u\n",
				    cmd_request_size, cmd_type);

		return -EINVAL;
	}

	if (!cmd_reply) {
		dev_err_ratelimited(&pdev->dev, "Null cmd reply for cmd type=%u\n",
				    cmd_type);

		return -EINVAL;
	}

	if (cmd_reply_size > NE_RECV_DATA_SIZE) {
		dev_err_ratelimited(&pdev->dev, "Invalid reply size=%zu for cmd type=%u\n",
				    cmd_reply_size, cmd_type);

		return -EINVAL;
	}

retry:
	/*
	 * Use this mutex so that the PCI device handles one command request at
	 * a time. A slot being freed can hold it for minutes, so let a task
	 * that waits for it be killed, unless the task frees a slot or takes
	 * the slot pool back: release and unbind have to finish those for a
	 * process that is being killed too.
	 */
	if (ne_cmd_frees_slot(cmd_type) || cmd_type == SLOT_POOL_SHUTDOWN) {
		ne_mutex_lock_idle(&ne_pci_dev->pci_dev_mutex);
	} else {
		rc = mutex_lock_killable(&ne_pci_dev->pci_dev_mutex);
		if (rc)
			return rc;
	}

	if (ne_pci_dev->failed) {
		rc = -ENODEV;

		goto unlock_mutex;
	}

	if (deadline && time_after_eq(jiffies, deadline)) {
		dev_err_ratelimited(&pdev->dev,
				    "Device asked to retry cmd type=%u, giving up\n",
				    cmd_type);

		rc = -EAGAIN;

		goto unlock_mutex;
	}

	atomic_set(&ne_pci_dev->cmd_reply_avail, 0);

	ne_submit_request(pdev, cmd_type, cmd_request, cmd_request_size);

	rc = ne_wait_for_reply(pdev, ne_cmd_frees_slot(cmd_type) ?
				     NE_FREE_TIMEOUT_MSECS :
				     NE_DEFAULT_TIMEOUT_MSECS);
	if (rc < 0) {
		/*
		 * A reply does not name the command it answers, so a reply that
		 * comes after this would be read as the answer to the next one.
		 */
		ne_pci_dev->failed = true;

		dev_err(&pdev->dev, "No reply for cmd type=%u, not sending more cmds\n",
			cmd_type);

		goto unlock_mutex;
	}

	ne_retrieve_reply(pdev, cmd_reply, cmd_reply_size);

	atomic_set(&ne_pci_dev->cmd_reply_avail, 0);

	if (cmd_reply->rc == -EAGAIN) {
		/*
		 * The device answered, so nothing is in flight and another
		 * command may go out while this one waits to be sent again.
		 */
		mutex_unlock(&ne_pci_dev->pci_dev_mutex);

		if (!deadline) {
			unsigned int budget_msecs = ne_cmd_frees_slot(cmd_type) ?
						    NE_FREE_TIMEOUT_MSECS :
						    NE_CMD_RETRY_TOTAL_MSECS;

			deadline = jiffies + msecs_to_jiffies(budget_msecs);
		}

		msleep(delay_msecs);
		delay_msecs = min(delay_msecs * 2, NE_CMD_RETRY_MAX_MSECS);

		goto retry;
	}

	if (cmd_reply->rc < 0) {
		rc = cmd_reply->rc;

		if (rc == -ENOSPC) {
			dev_info_ratelimited(&pdev->dev,
					     "No room for cmd type=%u [rc=%d]\n",
					     cmd_type, rc);
		} else if (rc == -NE_ERR_TOO_MANY_ENCLAVES) {
			dev_info_ratelimited(&pdev->dev,
					     "Enclave quota reached for cmd type=%u [rc=%d]\n",
					     cmd_type, rc);
		} else {
			dev_err_ratelimited(&pdev->dev, "Error in cmd process logic, cmd type=%u [rc=%d]\n",
					    cmd_type, rc);
		}

		goto unlock_mutex;
	}

	rc = 0;

unlock_mutex:
	/*
	 * A device that does not stop or free a slot leaves the driver unable
	 * to tell what the slot still uses, so treat it like one that did not
	 * answer.
	 */
	if (rc < 0 && !ne_pci_dev->failed && ne_cmd_frees_slot(cmd_type)) {
		ne_pci_dev->failed = true;

		dev_err(&pdev->dev, "Slot not freed, cmd type=%u [rc=%d], not sending more cmds\n",
			cmd_type, rc);
	}

	mutex_unlock(&ne_pci_dev->pci_dev_mutex);

	return rc;
}

/**
 * ne_reply_handler() - Interrupt handler for retrieving a reply matching a
 *			request sent to the PCI device for enclave lifetime
 *			management.
 * @irq:	Received interrupt for a reply sent by the PCI device.
 * @args:	PCI device private data structure.
 *
 * Context: Interrupt context.
 * Return:
 * * IRQ_HANDLED on handled interrupt.
 */
static irqreturn_t ne_reply_handler(int irq, void *args)
{
	struct ne_pci_dev *ne_pci_dev = (struct ne_pci_dev *)args;

	atomic_set(&ne_pci_dev->cmd_reply_avail, 1);

	/* TODO: Update to _interruptible. */
	wake_up(&ne_pci_dev->cmd_reply_wait_q);

	return IRQ_HANDLED;
}

/**
 * ne_event_work_handler() - Work queue handler for notifying enclaves on a
 *			     state change received by the event interrupt
 *			     handler.
 * @work:	Item containing the NE PCI device for which an out-of-band event
 *		was issued.
 *
 * An out-of-band event is being issued by the Nitro Hypervisor when at least
 * one enclave is changing state without client interaction.
 *
 * Context: Work queue context.
 */
static void ne_event_work_handler(struct work_struct *work)
{
	struct ne_pci_dev_cmd_reply cmd_reply = {};
	struct ne_enclave *ne_enclave = NULL;
	struct ne_pci_dev *ne_pci_dev =
		container_of(work, struct ne_pci_dev, notify_work);
	struct pci_dev *pdev = ne_pci_dev->pdev;
	int rc = -EINVAL;
	struct slot_info_req slot_info_req = {};

	/*
	 * A release holds these locks for as long as the device takes to free
	 * the slot, which can be minutes, so wait killable: that is not
	 * reported as a hung task. The worker gets no signal, so the locks do
	 * not fail.
	 */
	if (mutex_lock_killable(&ne_pci_dev->enclaves_list_mutex))
		return;

	/*
	 * Iterate over all enclaves registered for the Nitro Enclaves
	 * PCI device and determine for which enclave(s) the out-of-band event
	 * is corresponding to.
	 */
	list_for_each_entry(ne_enclave, &ne_pci_dev->enclaves_list, enclave_list_entry) {
		/*
		 * An enclave that is not running gets no event, and one that is
		 * being set up can hold its mutex for long, so pass over it
		 * without waiting for the mutex. Its start queues this work
		 * again.
		 */
		if (READ_ONCE(ne_enclave->state) != NE_STATE_RUNNING)
			continue;

		if (mutex_lock_killable(&ne_enclave->enclave_info_mutex))
			break;

		/*
		 * Enclaves that were never started cannot receive out-of-band
		 * events.
		 */
		if (ne_enclave->state != NE_STATE_RUNNING)
			goto unlock;

		slot_info_req.slot_uid = ne_enclave->slot_uid;

		rc = ne_do_request(pdev, SLOT_INFO,
				   &slot_info_req, sizeof(slot_info_req),
				   &cmd_reply, sizeof(cmd_reply));
		if (rc < 0) {
			dev_err(&pdev->dev, "Error in slot info [rc=%d]\n", rc);

			goto unlock;
		}

		/* Notify enclave process that the enclave state changed. */
		if (ne_enclave->state != cmd_reply.info.state) {
			WRITE_ONCE(ne_enclave->state, cmd_reply.info.state);

			ne_enclave->has_event = true;

			wake_up_interruptible(&ne_enclave->eventq);
		}

unlock:
		 mutex_unlock(&ne_enclave->enclave_info_mutex);
	}

	mutex_unlock(&ne_pci_dev->enclaves_list_mutex);
}

/**
 * ne_event_handler() - Interrupt handler for PCI device out-of-band events.
 *			This interrupt does not supply any data in the MMIO
 *			region. It notifies a change in the state of any of
 *			the launched enclaves.
 * @irq:	Received interrupt for an out-of-band event.
 * @args:	PCI device private data structure.
 *
 * Context: Interrupt context.
 * Return:
 * * IRQ_HANDLED on handled interrupt.
 */
static irqreturn_t ne_event_handler(int irq, void *args)
{
	struct ne_pci_dev *ne_pci_dev = (struct ne_pci_dev *)args;

	queue_work(ne_pci_dev->event_wq, &ne_pci_dev->notify_work);

	return IRQ_HANDLED;
}

/**
 * ne_setup_msix() - Setup MSI-X vectors for the PCI device.
 * @pdev:	PCI device to setup the MSI-X for.
 *
 * Context: Process context.
 * Return:
 * * 0 on success.
 * * Negative return value on failure.
 */
static int ne_setup_msix(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	int nr_vecs = 0;
	int rc = -EINVAL;

	nr_vecs = pci_msix_vec_count(pdev);
	if (nr_vecs < 0) {
		rc = nr_vecs;

		dev_err(&pdev->dev, "Error in getting vec count [rc=%d]\n", rc);

		return rc;
	}

	rc = pci_alloc_irq_vectors(pdev, nr_vecs, nr_vecs, PCI_IRQ_MSIX);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in alloc MSI-X vecs [rc=%d]\n", rc);

		return rc;
	}

	/*
	 * This IRQ gets triggered every time the PCI device responds to a
	 * command request. The reply is then retrieved, reading from the MMIO
	 * space of the PCI device.
	 */
	rc = request_irq(pci_irq_vector(pdev, NE_VEC_REPLY), ne_reply_handler,
			 0, "enclave_cmd", ne_pci_dev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in request irq reply [rc=%d]\n", rc);

		goto free_irq_vectors;
	}

	ne_pci_dev->event_wq = create_singlethread_workqueue("ne_pci_dev_wq");
	if (!ne_pci_dev->event_wq) {
		rc = -ENOMEM;

		dev_err(&pdev->dev, "Cannot get wq for dev events [rc=%d]\n", rc);

		goto free_reply_irq_vec;
	}

	INIT_WORK(&ne_pci_dev->notify_work, ne_event_work_handler);

	/*
	 * This IRQ gets triggered every time any enclave's state changes. Its
	 * handler then scans for the changes and propagates them to the user
	 * space.
	 */
	rc = request_irq(pci_irq_vector(pdev, NE_VEC_EVENT), ne_event_handler,
			 0, "enclave_evt", ne_pci_dev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in request irq event [rc=%d]\n", rc);

		goto destroy_wq;
	}

	return 0;

destroy_wq:
	destroy_workqueue(ne_pci_dev->event_wq);
free_reply_irq_vec:
	free_irq(pci_irq_vector(pdev, NE_VEC_REPLY), ne_pci_dev);
free_irq_vectors:
	pci_free_irq_vectors(pdev);

	return rc;
}

/**
 * ne_teardown_msix() - Teardown MSI-X vectors for the PCI device.
 * @pdev:	PCI device to teardown the MSI-X for.
 *
 * Context: Process context.
 */
static void ne_teardown_msix(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	free_irq(pci_irq_vector(pdev, NE_VEC_EVENT), ne_pci_dev);

	flush_work(&ne_pci_dev->notify_work);
	destroy_workqueue(ne_pci_dev->event_wq);

	free_irq(pci_irq_vector(pdev, NE_VEC_REPLY), ne_pci_dev);

	pci_free_irq_vectors(pdev);
}

/**
 * ne_pci_dev_enable() - Select the PCI device version and enable it.
 * @pdev:	PCI device to select version for and then enable.
 *
 * Context: Process context.
 * Return:
 * * 0 on success.
 * * Negative return value on failure.
 */
static int ne_pci_dev_enable(struct pci_dev *pdev)
{
	u8 dev_enable_reply = 0;
	u16 dev_version_reply = 0;
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	iowrite16(NE_VERSION_MAX, ne_pci_dev->iomem_base + NE_VERSION);

	dev_version_reply = ioread16(ne_pci_dev->iomem_base + NE_VERSION);
	if (dev_version_reply != NE_VERSION_MAX) {
		dev_err(&pdev->dev, "Error in pci dev version cmd\n");

		return -EIO;
	}

	iowrite8(NE_ENABLE_ON, ne_pci_dev->iomem_base + NE_ENABLE);

	dev_enable_reply = ioread8(ne_pci_dev->iomem_base + NE_ENABLE);
	if (dev_enable_reply != NE_ENABLE_ON) {
		dev_err(&pdev->dev, "Error in pci dev enable cmd\n");

		return -EIO;
	}

	return 0;
}

/**
 * ne_pci_dev_disable() - Disable the PCI device.
 * @pdev:	PCI device to disable.
 *
 * Context: Process context.
 */
static void ne_pci_dev_disable(struct pci_dev *pdev)
{
	u8 dev_disable_reply = 0;
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	int rc;

	iowrite8(NE_ENABLE_OFF, ne_pci_dev->iomem_base + NE_ENABLE);

	/*
	 * Check for NE_ENABLE_OFF in a loop, to handle cases when the device
	 * state is not immediately set to disabled and going through a
	 * transitory state of disabling.
	 */
	rc = readx_poll_timeout(ioread8, ne_pci_dev->iomem_base + NE_ENABLE,
				dev_disable_reply,
				dev_disable_reply == NE_ENABLE_OFF,
				10 * USEC_PER_MSEC,
				NE_FREE_TIMEOUT_MSECS * USEC_PER_MSEC);
	if (rc < 0)
		dev_err(&pdev->dev, "Error in pci dev disable cmd\n");
}

/**
 * ne_pci_dev_detach_enclaves() - Cut the enclaves off the NE PCI device that
 *				  goes away.
 * @ne_pci_dev:	Private data associated with the PCI device.
 *
 * A device with a slot pool refuses SLOT_POOL_SHUTDOWN while one of its slots
 * is in use, and the pages it was donated would stay with it. Each enclave is
 * therefore stopped and its slot freed here, before ne_slot_pool_release()
 * runs, the same way as on release. An enclave gives its memory and CPUs back
 * when its file is released, if the device freed its slot here. An enclave
 * whose file is already gone is one the device did not free on release, and
 * it keeps both.
 *
 * Context: Process context. This function is called with ne_devs.lock held
 *	    for writing.
 */
static void ne_pci_dev_detach_enclaves(struct ne_pci_dev *ne_pci_dev)
{
	struct ne_enclave *ne_enclave = NULL;
	struct ne_enclave *ne_enclave_tmp = NULL;

	/*
	 * The event worker can hold the list mutex across a command to every
	 * running enclave, so wait for it idle.
	 */
	ne_mutex_lock_idle(&ne_pci_dev->enclaves_list_mutex);

	list_for_each_entry_safe(ne_enclave, ne_enclave_tmp,
				 &ne_pci_dev->enclaves_list, enclave_list_entry) {
		list_del(&ne_enclave->enclave_list_entry);

		mutex_lock(&ne_enclave->enclave_info_mutex);

		ne_enclave->slot_freed = !ne_enclave_free_slot(ne_pci_dev, ne_enclave);
		ne_enclave->detached = true;
		ne_enclave->has_event = true;

		wake_up_interruptible(&ne_enclave->eventq);

		mutex_unlock(&ne_enclave->enclave_info_mutex);
	}

	mutex_unlock(&ne_pci_dev->enclaves_list_mutex);
}

/**
 * ne_slot_pool_read_geometry() - Read how much memory the slot pool wants.
 * @pdev:	PCI device to read the slot pool registers of.
 *
 * The slot pool registers only exist on a device that publishes a
 * vendor-specific capability, so a device without one keeps a zero ceiling and
 * reads no slot pool register at all. A device that stores its slot
 * descriptors itself reports a zero ceiling and the driver donates nothing to
 * it. A device that asks for parent memory is only usable if it asks in units
 * the driver can allocate, so a granularity other than 2 MiB leaves the
 * ceiling at zero as well.
 *
 * Context: Process context.
 */
static void ne_slot_pool_read_geometry(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	u32 size, align;

	if (!ne_pci_dev->has_vendor_cap)
		return;

	ne_pci_dev->slot_pool_max = ioread16(ne_pci_dev->iomem_base + NE_SLOT_POOL_MAX);
	if (!ne_pci_dev->slot_pool_max)
		return;

	size = ioread32(ne_pci_dev->iomem_base + NE_SLOT_POOL_GRAN_SIZE);
	align = ioread32(ne_pci_dev->iomem_base + NE_SLOT_POOL_GRAN_ALIGN);
	if (size != SZ_2M || align != SZ_2M) {
		dev_dbg(&pdev->dev, "Slot pool granularity size=%u align=%u unusable\n",
			size, align);

		ne_pci_dev->slot_pool_max = 0;

		return;
	}

	ne_pci_dev->slot_pool_gran = size;
}

/**
 * ne_slot_pool_donate_base() - Donate the base run of the slot pool.
 * @pdev:	PCI device to donate to.
 *
 * The device turns down a donation to the slot pool until it has the base
 * run, so the base run is donated before any other donation. Donating a
 * second time is a no-op.
 *
 * A donation the device never answered was submitted with the run's physical
 * address in it, so the run is recorded as donated and left to
 * ne_slot_pool_release() rather than given back.
 *
 * Context: Process context. This function is called with the enclaves list
 *	    mutex held.
 * Return:
 * * 0 on success or if the base run has already been donated.
 * * Negative return value on failure.
 * * -ETIMEDOUT, or any other code ne_request_unanswered() names, if the
 *   request went unanswered, in which case the run stays recorded as donated
 *   because the driver cannot establish that the device refused it. A device
 *   that answers such a code itself lands here too and costs one held run.
 */
static int ne_slot_pool_donate_base(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	struct ne_pci_dev_cmd_reply cmd_reply = {};
	struct slot_pool_donate_req donate_req = {};
	struct cma *cma = NULL;
	unsigned long nr_pages;
	struct page *page;
	u32 size;
	int rc;

	if (ne_pci_dev->slot_pool_base_page)
		return 0;

	size = ioread32(ne_pci_dev->iomem_base + NE_SLOT_POOL_BASE_SIZE);
	if (!size || !IS_ALIGNED(size, PAGE_SIZE)) {
		dev_warn(&pdev->dev, "Slot pool base size=%u unusable\n", size);

		return -EOPNOTSUPP;
	}

	nr_pages = size >> PAGE_SHIFT;

	page = ne_alloc_contig(nr_pages, numa_node_id(), &cma);
	if (IS_ERR_OR_NULL(page)) {
		rc = page ? PTR_ERR(page) : -ENOMEM;

		dev_warn(&pdev->dev,
			 "Slot pool base size=%u not allocated on node %d [rc=%d]\n",
			 size, numa_node_id(), rc);

		return rc;
	}

	donate_req.paddr = page_to_phys(page);

	rc = ne_do_request(pdev, SLOT_POOL_BASE_DONATE,
			   &donate_req, sizeof(donate_req),
			   &cmd_reply, sizeof(cmd_reply));
	if (rc < 0) {
		dev_err_ratelimited(&pdev->dev, "Error in slot pool base donate [rc=%d]\n",
				    rc);

		/*
		 * A request the device never answered was submitted with the
		 * run's physical address in it, and there is nothing to cancel
		 * it with, so the device may take the run yet.
		 * ne_request_unanswered() picks out that case. Record the run as
		 * donated, so that ne_slot_pool_release() owns it from here the
		 * way it owns a donation the device accepted. The errors left
		 * over say the device answered to refuse the donation, or never
		 * saw it, and the run is the parent's again.
		 */
		if (ne_request_unanswered(rc)) {
			ne_pci_dev->slot_pool_base_page = page;
			ne_pci_dev->slot_pool_base_cma = cma;
			ne_pci_dev->slot_pool_base_nr_pages = nr_pages;
		} else {
			ne_contig_free_run(cma, page, nr_pages);
		}

		return rc;
	}

	ne_pci_dev->slot_pool_base_page = page;
	ne_pci_dev->slot_pool_base_cma = cma;
	ne_pci_dev->slot_pool_base_nr_pages = nr_pages;

	return 0;
}

/**
 * ne_slot_pool_donate() - Donate one granularity of pages to the slot pool.
 * @pdev:	PCI device to donate to.
 *
 * A donation raises the number of slots the pool has room for, up to the
 * ceiling the device reports, and a pool that has reached that ceiling takes no
 * further donation.
 *
 * Context: Process context. This function is called with the enclaves list
 *	    mutex held.
 * Return:
 * * 0 on success.
 * * -ENOSPC if the pool has reached the ceiling the device reports.
 * * Negative return value on failure.
 * * -ETIMEDOUT, or any other code ne_request_unanswered() names, if the
 *   request went unanswered, in which case the run stays recorded as donated
 *   because the driver cannot establish that the device refused it. A device
 *   that answers such a code itself lands here too and costs one held run.
 */
static int ne_slot_pool_donate(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	struct ne_pci_dev_cmd_reply cmd_reply = {};
	struct slot_pool_donate_req donate_req = {};
	struct cma *cma = NULL;
	unsigned long nr_pages;
	struct page *page;
	int rc;

	if (ne_pci_dev->slot_pool_page)
		return 0;

	if (!ne_pci_dev->slot_pool_gran)
		return -EOPNOTSUPP;

	if (ioread16(ne_pci_dev->iomem_base + NE_SLOT_POOL_LIMIT) >=
	    ne_pci_dev->slot_pool_max)
		return -ENOSPC;

	nr_pages = ne_pci_dev->slot_pool_gran >> PAGE_SHIFT;

	page = ne_alloc_contig(nr_pages, numa_node_id(), &cma);
	if (IS_ERR_OR_NULL(page)) {
		rc = page ? PTR_ERR(page) : -ENOMEM;

		dev_warn(&pdev->dev,
			 "Slot pool granularity size=%u not allocated on node %d [rc=%d]\n",
			 ne_pci_dev->slot_pool_gran, numa_node_id(), rc);

		return rc;
	}

	donate_req.paddr = page_to_phys(page);

	rc = ne_do_request(pdev, SLOT_POOL_DONATE,
			   &donate_req, sizeof(donate_req),
			   &cmd_reply, sizeof(cmd_reply));
	if (rc < 0) {
		dev_err_ratelimited(&pdev->dev, "Error in slot pool donate [rc=%d]\n", rc);

		/*
		 * Record a run whose donation went unanswered as donated
		 * instead of giving it back, as ne_slot_pool_donate_base()
		 * does and for the same reason.
		 */
		if (ne_request_unanswered(rc)) {
			ne_pci_dev->slot_pool_page = page;
			ne_pci_dev->slot_pool_cma = cma;
		} else {
			ne_contig_free_run(cma, page, nr_pages);
		}

		return rc;
	}

	ne_pci_dev->slot_pool_page = page;
	ne_pci_dev->slot_pool_cma = cma;

	return 0;
}

/**
 * ne_slot_pool_release() - Take the whole slot pool back from the device.
 * @pdev:	PCI device to take the pool back from.
 *
 * The device keeps a slot's descriptor in a page the parent donated, and
 * SLOT_POOL_SHUTDOWN names no slot, so a pool taken back while the device still
 * has a slot is parent memory the device goes on writing after the allocator has
 * handed it to somebody else. ne_pci_dev_detach_enclaves() frees the slot of
 * every enclave before this runs, and the device refuses SLOT_POOL_SHUTDOWN
 * while a slot it would not free is still in use. A SLOT_POOL_SHUTDOWN that
 * fails leaves the pages with the device whatever the failure was: a refusal
 * means the device still has the pool, and an answer that never came means it
 * may still have it.
 *
 * A donation that was never answered is recorded as donated, and the pages stay
 * with the device: ne_do_request() sends no command after one that went
 * unanswered, so SLOT_POOL_SHUTDOWN fails as well.
 *
 * Context: Process context.
 */
static void ne_slot_pool_release(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);
	struct ne_pci_dev_cmd_reply cmd_reply = {};
	struct slot_pool_shutdown_req shutdown_req = {};
	int rc;

	if (!ne_pci_dev->slot_pool_base_page)
		return;

	mutex_lock(&ne_pci_dev->enclaves_list_mutex);

	rc = ne_do_request(pdev, SLOT_POOL_SHUTDOWN,
			   &shutdown_req, sizeof(shutdown_req),
			   &cmd_reply, sizeof(cmd_reply));
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in slot pool shutdown [rc=%d]\n", rc);

		goto unlock_mutex;
	}

	if (ne_pci_dev->slot_pool_page) {
		ne_contig_free_run(ne_pci_dev->slot_pool_cma,
				   ne_pci_dev->slot_pool_page,
				   ne_pci_dev->slot_pool_gran >> PAGE_SHIFT);

		ne_pci_dev->slot_pool_page = NULL;
		ne_pci_dev->slot_pool_cma = NULL;
	}

	ne_contig_free_run(ne_pci_dev->slot_pool_base_cma,
			   ne_pci_dev->slot_pool_base_page,
			   ne_pci_dev->slot_pool_base_nr_pages);

	ne_pci_dev->slot_pool_base_page = NULL;
	ne_pci_dev->slot_pool_base_cma = NULL;

unlock_mutex:
	mutex_unlock(&ne_pci_dev->enclaves_list_mutex);
}

/**
 * ne_pci_probe() - Probe function for the NE PCI device.
 * @pdev:	PCI device to match with the NE PCI driver.
 * @id :	PCI device id table associated with the NE PCI driver.
 *
 * Context: Process context.
 * Return:
 * * 0 on success.
 * * Negative return value on failure.
 */
static int ne_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct ne_pci_dev *ne_pci_dev = NULL;
	int rc = -EINVAL;

	ne_pci_dev = kzalloc_obj(*ne_pci_dev);
	if (!ne_pci_dev)
		return -ENOMEM;

	rc = pci_enable_device(pdev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in pci dev enable [rc=%d]\n", rc);

		goto free_ne_pci_dev;
	}

	pci_set_master(pdev);

	rc = pci_request_regions_exclusive(pdev, "nitro_enclaves");
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in pci request regions [rc=%d]\n", rc);

		goto disable_pci_dev;
	}

	ne_pci_dev->iomem_base = pci_iomap(pdev, PCI_BAR_NE, 0);
	if (!ne_pci_dev->iomem_base) {
		rc = -ENOMEM;

		dev_err(&pdev->dev, "Error in pci iomap [rc=%d]\n", rc);

		goto release_pci_regions;
	}

	pci_set_drvdata(pdev, ne_pci_dev);

	atomic_set(&ne_pci_dev->cmd_reply_avail, 0);
	init_waitqueue_head(&ne_pci_dev->cmd_reply_wait_q);
	INIT_LIST_HEAD(&ne_pci_dev->enclaves_list);
	mutex_init(&ne_pci_dev->enclaves_list_mutex);
	mutex_init(&ne_pci_dev->pci_dev_mutex);
	ne_pci_dev->pdev = pdev;

	/*
	 * The registers past the command interface only exist on a device that
	 * publishes a vendor-specific capability, and a read of a register the
	 * device does not implement has no defined value. The answer holds for
	 * the life of the device, so look it up once here.
	 */
	ne_pci_dev->has_vendor_cap =
		pci_find_capability(pdev, PCI_CAP_ID_VNDR) != 0;

	rc = ne_setup_msix(pdev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in pci dev msix setup [rc=%d]\n", rc);

		goto iounmap_pci_bar;
	}

	ne_pci_dev_disable(pdev);

	rc = ne_pci_dev_enable(pdev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in ne_pci_dev enable [rc=%d]\n", rc);

		goto teardown_msix;
	}

	down_write(&ne_devs.lock);

	/*
	 * The driver keeps a single device in ne_devs, and the enclaves and the
	 * misc device belong to it.
	 */
	if (ne_devs.ne_pci_dev) {
		dev_err(&pdev->dev, "Another NE PCI device is bound already\n");

		rc = -EBUSY;

		goto unlock_ne_devs;
	}

	ne_devs.ne_pci_dev = ne_pci_dev;

	ne_slot_pool_read_geometry(pdev);

	if (ne_pci_dev->slot_pool_max) {
		const char *stage;

		mutex_lock(&ne_pci_dev->enclaves_list_mutex);

		rc = ne_slot_pool_donate_base(pdev);
		if (rc < 0) {
			stage = "base";
		} else {
			rc = ne_slot_pool_donate(pdev);
			stage = "granularity";
		}

		mutex_unlock(&ne_pci_dev->enclaves_list_mutex);

		if (rc < 0)
			dev_warn(&pdev->dev,
				 "No slot donated to the slot pool [stage=%s rc=%d]\n",
				 stage, rc);
	}

	rc = misc_register(ne_devs.ne_misc_dev);
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in misc dev register [rc=%d]\n", rc);

		goto disable_ne_pci_dev;
	}

	up_write(&ne_devs.lock);

	rc = ne_cpu_pool_sysfs_init();
	if (rc < 0) {
		dev_err(&pdev->dev, "Error in cpu pool sysfs init [rc=%d]\n",
			rc);

		goto deregister_misc_dev;
	}

	return 0;

deregister_misc_dev:
	down_write(&ne_devs.lock);
	ne_pci_dev_detach_enclaves(ne_pci_dev);
	misc_deregister(ne_devs.ne_misc_dev);
disable_ne_pci_dev:
	ne_slot_pool_release(pdev);
	ne_devs.ne_pci_dev = NULL;
unlock_ne_devs:
	up_write(&ne_devs.lock);
	ne_pci_dev_disable(pdev);
teardown_msix:
	ne_teardown_msix(pdev);
iounmap_pci_bar:
	pci_set_drvdata(pdev, NULL);
	pci_iounmap(pdev, ne_pci_dev->iomem_base);
release_pci_regions:
	pci_release_regions(pdev);
disable_pci_dev:
	pci_disable_device(pdev);
free_ne_pci_dev:
	kfree(ne_pci_dev);

	return rc;
}

/**
 * ne_pci_remove() - Remove function for the NE PCI device.
 * @pdev:	PCI device associated with the NE PCI driver.
 *
 * Context: Process context.
 */
static void ne_pci_remove(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	ne_cpu_pool_sysfs_exit();

	down_write(&ne_devs.lock);

	ne_pci_dev_detach_enclaves(ne_pci_dev);

	misc_deregister(ne_devs.ne_misc_dev);

	ne_slot_pool_release(pdev);

	ne_devs.ne_pci_dev = NULL;

	ne_pci_dev_disable(pdev);

	ne_teardown_msix(pdev);

	pci_set_drvdata(pdev, NULL);

	pci_iounmap(pdev, ne_pci_dev->iomem_base);

	pci_release_regions(pdev);

	pci_disable_device(pdev);

	kfree(ne_pci_dev);

	up_write(&ne_devs.lock);
}

/**
 * ne_pci_shutdown() - Shutdown function for the NE PCI device.
 * @pdev:	PCI device associated with the NE PCI driver.
 *
 * Context: Process context.
 */
static void ne_pci_shutdown(struct pci_dev *pdev)
{
	struct ne_pci_dev *ne_pci_dev = pci_get_drvdata(pdev);

	if (!ne_pci_dev)
		return;

	ne_cpu_pool_sysfs_exit();

	down_write(&ne_devs.lock);

	ne_pci_dev_detach_enclaves(ne_pci_dev);

	misc_deregister(ne_devs.ne_misc_dev);

	ne_slot_pool_release(pdev);

	ne_devs.ne_pci_dev = NULL;

	ne_pci_dev_disable(pdev);

	ne_teardown_msix(pdev);

	pci_set_drvdata(pdev, NULL);

	pci_iounmap(pdev, ne_pci_dev->iomem_base);

	pci_release_regions(pdev);

	pci_disable_device(pdev);

	kfree(ne_pci_dev);

	up_write(&ne_devs.lock);
}

/*
 * TODO: Add suspend / resume functions for power management w/ CONFIG_PM, if
 * needed.
 */
/* NE PCI device driver. */
struct pci_driver ne_pci_driver = {
	.name		= "nitro_enclaves",
	.id_table	= ne_pci_ids,
	.probe		= ne_pci_probe,
	.remove		= ne_pci_remove,
	.shutdown	= ne_pci_shutdown,
};
