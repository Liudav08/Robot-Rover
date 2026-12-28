"""Serves the dashboard page and passes messages between it and the arms.

Only reachable from this computer. Run it with start.py.
"""

import argparse
import asyncio
import json
import logging
import sys
import webbrowser
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import WSMsgType, web

from arms import ArmError
from control import Controller, IdentityError, Settings

HERE = Path(__file__).parent
HOST = '127.0.0.1'            # this computer only: anyone who can open the page can move the arms
SEND_RATE = 25                # updates a second to the page
STARTS_MOTION = ('follow', 'go_to_rest')
COMMANDS = {'scan', 'connect', 'disconnect', 'follow', 'go_to_rest', 'stop', 'motors_off',
            'set_speed', 'save_rest', 'reset_rest', 'forget_arms'}

CONTROLLER = web.AppKey('controller', Controller)


def from_our_page(request):
    """True only for our own page, so another website can't control the arms."""
    names = ('127.0.0.1', 'localhost')
    origin = request.headers.get('Origin', '')
    return urlsplit(f'//{request.host}').hostname in names and origin == f'http://{request.host}'


async def live(request):
    if not from_our_page(request):
        raise web.HTTPForbidden(text='Open the dashboard from this computer.')
    controller = request.app[CONTROLLER]
    socket = web.WebSocketResponse(heartbeat=2)       # notices a dead page within seconds
    await socket.prepare(request)
    in_control = False         # did this page start the current motion?

    async def send_updates():
        while not socket.closed:
            await socket.send_json({'update': controller.snapshot, 'stalled': controller.stalled()})
            await asyncio.sleep(1 / SEND_RATE)

    def begin(message):
        """Hand the command to the control thread now, in the order it arrived."""
        command, options = message.get('command'), message.get('options') or {}
        if command not in COMMANDS:
            refused = asyncio.get_running_loop().create_future()
            refused.set_exception(ArmError('Unknown command.'))
            return refused
        return asyncio.wrap_future(controller.call(command, **options))

    async def answer(message, result):
        """Wait for a command to finish and send the page its result."""
        reply = {'reply': message.get('id')}
        try:
            reply['result'] = await result
        except ArmError as error:
            reply['error'] = str(error)
            reply['identity'] = isinstance(error, IdentityError)
        except Exception as error:
            logging.exception('Command failed')
            reply['error'] = f'Something went wrong: {error}'
        if not socket.closed:
            await socket.send_json(reply)

    updates = asyncio.create_task(send_updates())
    tasks = set()
    try:
        async for received in socket:
            if received.type != WSMsgType.TEXT:
                continue
            message = json.loads(received.data)
            if message.get('command') in STARTS_MOTION:
                in_control = True
            elif message.get('command') == 'stop':
                in_control = False
            # Only the answer is waited for in the background. If the command were too, a page
            # that starts a move and closes could have its 'page closed' handled first.
            task = asyncio.create_task(answer(message, begin(message)))
            tasks.add(task)
            task.add_done_callback(tasks.discard)
    finally:
        updates.cancel()
        if in_control:
            controller.call('page_closed')
    return socket


async def index(_request):
    return web.FileResponse(HERE / 'web' / 'index.html')


@web.middleware
async def no_cache(request, handler):
    response = await handler(request)
    response.headers.setdefault('Cache-Control', 'no-cache')
    return response


def make_app(controller):
    app = web.Application(middlewares=[no_cache])
    app[CONTROLLER] = controller
    app.router.add_get('/', index)
    app.router.add_get('/live', live)
    app.router.add_static('/', HERE / 'web')
    return app


async def serve(port, open_browser):
    controller = Controller(Settings(HERE / 'settings.json'))
    runner = web.AppRunner(make_app(controller), access_log=None, shutdown_timeout=1)
    await runner.setup()
    try:
        await web.TCPSite(runner, HOST, port).start()
    except OSError:
        await runner.cleanup()
        sys.exit(f'The dashboard seems to be running already: open http://localhost:{port}\n'
                 f'If that is something else, use another port: python3 start.py --port {port + 1}')
    controller.start()
    url = f'http://localhost:{port}'
    print(f'\nArm dashboard: {url}\nPress Ctrl+C here to stop it.\n')
    if open_browser:
        webbrowser.open(url)
    try:
        await asyncio.Event().wait()
    finally:
        if controller.shut_down():
            print('\nThe motors are still on, so the arm does not fall. To turn them off: hold the '
                  'arm,\nstart the dashboard again, connect, and press "Motors off".')
        await runner.cleanup()


def main():
    parser = argparse.ArgumentParser(description='SO-101 arm dashboard')
    parser.add_argument('--port', type=int, default=8101)
    parser.add_argument('--no-browser', action='store_true', help="don't open the page")
    options = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(levelname)s: %(message)s')
    try:
        asyncio.run(serve(options.port, not options.no_browser))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
