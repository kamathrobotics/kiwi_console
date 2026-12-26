// The viewer's Worker: the library's displays plus Kiwi's.
import { serveViewer } from 'zenoh-ros-web/viz';
import { registerDisplays } from './displays.ts';

serveViewer(registerDisplays);
