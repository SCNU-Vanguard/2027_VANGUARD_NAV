"""Serialized asynchronous action lifecycle; no new goal until the old one is terminal."""


class GoalManager:
    def __init__(self, client, make_goal, on_success, now, success_status=4,
                 retry_delay=2.0, max_attempts=3, operation_timeout=5.0, goal_timeout=90.0):
        self.client = client
        self.make_goal = make_goal
        self.on_success = on_success
        self.now = now
        self.success_status = success_status
        self.retry_delay = retry_delay
        self.max_attempts = max_attempts
        self.operation_timeout = operation_timeout
        self.goal_timeout = goal_timeout
        self.desired = None
        self.job = None
        self.completed = None
        self.attempts = 0
        self.retry_at = 0.0
        self.fault = ''
        self.last_error = ''

    def tick(self, desired):
        now = self.now()
        if desired != self.desired:
            self.desired = desired
            self.completed = None
            self.attempts = 0
            self.retry_at = 0.0
            # A transport timeout cannot safely be cleared until the old goal is terminal.
            if self.job is None or not self.job.get('uncertain'):
                self.fault = ''
        if self.job is not None:
            job = self.job
            if desired != job['key']:
                job['obsolete'] = True
            if job['state'] in ('sending', 'canceling'):
                if now - job['since'] > self.operation_timeout:
                    job['uncertain'] = True
                    self.fault = f"{job['state']}_timeout"
            elif job['state'] == 'active' and now - job['since'] > self.goal_timeout:
                job['expired'] = True
            if (job['obsolete'] or job.get('expired') or job.get('uncertain')) and job.get('handle'):
                self._cancel(job)
            return
        if not desired or self.fault or self.completed == desired or now < self.retry_at:
            return
        if not self.client.server_is_ready():
            self.last_error = 'nav2_server_unavailable'
            return
        if self.attempts >= self.max_attempts:
            self.fault = 'navigation_retry_exhausted'
            return
        self.attempts += 1
        job = {'key': desired, 'state': 'sending', 'since': now, 'handle': None,
               'obsolete': False, 'expired': False, 'uncertain': False}
        self.job = job
        try:
            future = self.client.send_goal_async(self.make_goal(desired))
            future.add_done_callback(lambda future: self._accepted(job, future))
        except Exception as exc:
            self._failed(job, f'send_failed: {exc}')

    @property
    def active(self):
        return (self.job is not None and self.job['state'] == 'active'
                and not self.job['obsolete'] and not self.job['expired']
                and not self.fault and self.job['key'] == self.desired)

    def _accepted(self, job, future):
        if self.job is not job:
            return
        try:
            handle = future.result()
            if not handle.accepted:
                self._failed(job, 'goal_rejected')
                return
            job['handle'] = handle
            job['state'] = 'active'
            job['since'] = self.now()
            handle.get_result_async().add_done_callback(lambda future: self._result(job, future))
            if job['obsolete'] or job['uncertain'] or self.desired != job['key']:
                self._cancel(job)
        except Exception as exc:
            # If accepted but result subscription failed, ownership is uncertain: stop and cancel.
            if job['handle'] is not None:
                job['uncertain'] = True
                self.fault = f'result_transport_error: {exc}'
                self._cancel(job)
            else:
                self._failed(job, f'accept_failed: {exc}')

    def _cancel(self, job):
        if job['state'] == 'canceling':
            return
        job['state'] = 'canceling'
        job['since'] = self.now()
        try:
            job['handle'].cancel_goal_async().add_done_callback(
                lambda future: self._cancel_response(job, future))
        except Exception as exc:
            job['uncertain'] = True
            self.fault = f'cancel_transport_error: {exc}'

    def _cancel_response(self, job, future):
        if self.job is not job:
            return
        try:
            # Cancellation acknowledgement is NOT a terminal action result.
            future.result()
        except Exception as exc:
            job['uncertain'] = True
            self.fault = f'cancel_transport_error: {exc}'

    def _result(self, job, future):
        if self.job is not job:
            return
        try:
            result = future.result()
        except Exception as exc:
            job['uncertain'] = True
            self.fault = f'result_transport_error: {exc}'
            self._cancel(job)
            return
        self.job = None
        if job['uncertain']:
            self.fault = ''  # Terminal result resolves ownership uncertainty.
        if job['obsolete'] or job['key'] != self.desired:
            return
        if not job['expired'] and result.status == self.success_status:
            if self.on_success(*job['key']):
                self.completed = job['key']
                self.last_error = ''
                return
            self.last_error = 'nav2_success_outside_arrival_radius'
        else:
            self.last_error = 'goal_timeout' if job['expired'] else f'goal_status_{result.status}'
        self.retry_at = self.now() + self.retry_delay

    def _failed(self, job, reason):
        if self.job is job:
            self.job = None
            self.last_error = reason
            self.retry_at = self.now() + self.retry_delay

    def reset(self):
        if self.job is not None:
            return False
        self.fault = ''
        self.attempts = 0
        self.retry_at = 0.0
        self.completed = None
        return True
