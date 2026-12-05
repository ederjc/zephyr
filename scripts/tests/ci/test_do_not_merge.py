# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
from unittest.mock import MagicMock

import do_not_merge as sut
import pytest


@pytest.mark.parametrize("blocked", [False, True])
def test_user_owned_repository_keeps_merge_label_checks(monkeypatch, blocked):
    gh = MagicMock()
    monkeypatch.setattr(sut.github, "Github", lambda **kwargs: gh)
    monkeypatch.setattr(sut.github.Auth, "Token", lambda token: token)
    repo = gh.get_repo.return_value
    repo.raw_headers = {"x-ratelimit-remaining": "100"}
    repo.get_workflows.return_value = []
    pr = repo.get_pull.return_value
    pr.body = "USBFS driver"
    pr.get_labels.return_value = [SimpleNamespace(name="DNM")] if blocked else []

    args = ["-p", "7", "-o", "user-owner", "-r", "zephyr"]
    if blocked:
        with pytest.raises(SystemExit) as error:
            sut.main(args)
        assert error.value.code == 1
    else:
        sut.main(args)
    gh.get_repo.assert_called_once_with("user-owner/zephyr")
    gh.get_organization.assert_not_called()


@pytest.mark.parametrize("enabled", [False, True])
def test_manifest_wait_respects_workflow_enablement(monkeypatch, enabled):
    repo = MagicMock()
    repo.get_workflows.return_value = [
        SimpleNamespace(name="Manifest", state="active" if enabled else "disabled_manually")
    ]
    repo.get_workflow_runs.side_effect = [
        [SimpleNamespace(name="Manifest", status="in_progress", conclusion=None, html_url="")],
        [SimpleNamespace(name="Manifest", status="completed", conclusion="success", html_url="")],
    ]
    sleep = MagicMock()
    monkeypatch.setattr(sut.time, "sleep", sleep)

    sut.workflow_delay(repo, SimpleNamespace(head=SimpleNamespace(sha="revision")))

    if enabled:
        assert repo.get_workflow_runs.call_count == 2
        sleep.assert_called_once()
    else:
        repo.get_workflow_runs.assert_not_called()
        sleep.assert_not_called()
